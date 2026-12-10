"""Small, self-contained OSM tile map with offline coordinate-grid fallback.

Only visible tiles are requested. Tiles are cached in the user's writable
application data directory. Tk drawing/PhotoImage operations stay on UI thread.
No external Python packages required (Tk 8.6 PNG support).

OpenStreetMap map data (c) OpenStreetMap contributors, ODbL.
Tiles: https://tile.openstreetmap.org/ (usage policy applies).
"""
from __future__ import annotations

import math
import os
import time
from collections import OrderedDict
from email.utils import formatdate
import requests
from pathlib import Path
import queue
import threading
import tkinter as tk
from track_history import TrackHistory, TRACK_SECONDS, MAX_TRACK_POINTS
from chart_layers import RasterChart, VectorChart, render_raster, render_vector

from waypoints import WaypointList

TILE = 256
MAX_LAT = 85.05112878
INITIAL_LAT = 34.992910
INITIAL_LON = 128.675371


def mercator(lat: float, lon: float, zoom: int) -> tuple[float, float]:
    lat = max(-MAX_LAT, min(MAX_LAT, lat))
    scale = TILE * (2 ** zoom)
    lat_rad = math.radians(lat)
    x = (lon + 180.0) / 360.0 * scale
    y = (1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * scale
    return x, y


def inverse_mercator(x: float, y: float, zoom: int) -> tuple[float, float]:
    scale = TILE * (2 ** zoom)
    lat = math.degrees(math.atan(math.sinh(math.pi * (1 - 2 * y / scale))))
    lon = (x / scale * 360.0) % 360.0 - 180.0
    return lat, lon


def tile_cache_dir() -> Path:
    base = os.environ.get('LOCALAPPDATA') or os.path.expanduser('~/.cache')
    return Path(base) / 'USV_Manual_Control' / 'osm_tiles'


class MapCanvas(tk.Canvas):
    def __init__(self, parent: tk.Misc, *, on_waypoint_change=None, **kwargs) -> None:
        super().__init__(parent, background='#e9f0f5', highlightthickness=0, **kwargs)
        self.latitude = INITIAL_LAT
        self.longitude = INITIAL_LON
        self.zoom = 15
        self.follow = True
        self.position: tuple[float, float] | None = None
        self.yaw: float | None = None
        self.track = TrackHistory()  # one-hour GNSS history; spatially filtered / RAM bounded
        self.chart: RasterChart | VectorChart | None = None
        self._chart_photo = None
        self._chart_ready = None  # (chart-id,zoom,center-x,center-y,width,height)
        self._chart_jobs: queue.Queue = queue.Queue(maxsize=1)
        self._chart_results: queue.Queue = queue.Queue()
        self._chart_pending = None
        self._chart_margin = 160
        self.chart_error = None
        self.waypoints = WaypointList()  # manual map clicks, orange; NOT WP autopilot
        self.on_waypoint_change = on_waypoint_change
        self._pending_click_id: str | None = None
        self._dragged = False
        self._drag_initial: tuple[int, int] | None = None
        self._images: OrderedDict[tuple[int, int, int], tk.PhotoImage] = OrderedDict()
        self._image_cache_limit = 96  # ~24MB worst-case RGBA; keeps adjacent viewport tiles warm
        self._wanted: set[tuple[int, int, int]] = set()
        self._requested: set[tuple[int, int, int]] = set()
        self._failed: dict[tuple[int, int, int], float] = {}  # monotonic next retry
        self._tile_job_counter = 0
        self._redraw_pending = False
        self._jobs: queue.PriorityQueue = queue.PriorityQueue()
        self._results: queue.Queue = queue.Queue()
        self._drag_origin: tuple[int, int] | None = None
        self._cache_dir = tile_cache_dir()
        self._map_alive = True
        self.bind('<Configure>', lambda e: self.redraw())
        self.bind('<ButtonPress-1>', self._drag_start)
        self.bind('<B1-Motion>', self._drag_motion)
        self.bind('<ButtonRelease-1>', self._drag_end)
        self.bind('<MouseWheel>', self._mouse_wheel)
        self.bind('<Button-4>', lambda e: self.set_zoom(self.zoom + 1))
        self.bind('<Button-5>', lambda e: self.set_zoom(self.zoom - 1))
        self.bind('<Double-Button-1>', self._double_click)
        # Two HTTP keep-alive sessions fetch visible tiles concurrently; no background prefetch.
        self._workers = [threading.Thread(target=self._tile_worker, daemon=True,
                                          name=f'OSM-visible-tile-{i+1}') for i in range(2)]
        for worker in self._workers:
            worker.start()
        self._chart_worker_thread = threading.Thread(target=self._chart_worker,daemon=True)
        self._chart_worker_thread.start()
        self.after(80, self._process_tiles)
        self.after(180, self._process_chart)

    def set_follow(self, enabled: bool) -> None:
        self.follow = bool(enabled)
        if enabled and self.position:
            self.latitude, self.longitude = self.position
        self.redraw()

    def set_zoom(self, zoom: int) -> None:
        self.zoom = max(3, min(21, int(zoom)))
        # Keep previously viewed zoom levels in bounded RAM LRU cache.
        self.redraw()

    def set_position(self, latitude: float, longitude: float, yaw: float | None) -> None:
        if not (math.isfinite(latitude) and math.isfinite(longitude) and
                -90 <= latitude <= 90 and -180 <= longitude <= 180 and
                (latitude != 0 or longitude != 0)):
            return
        self.position = (latitude, longitude)
        self.yaw = yaw if yaw is not None and math.isfinite(yaw) else None
        if self.follow:
            self.latitude, self.longitude = latitude, longitude
        # Retain up to 60 minutes, <=72,000 points; minimum 1 m spacing.
        self.track.append(latitude, longitude)
        self._schedule_redraw()

    @staticmethod
    def _distance_m(a: tuple[float, float], b: tuple[float, float]) -> float:
        return math.hypot((a[0] - b[0]) * 111_000,
                          (a[1] - b[1]) * 111_000 * math.cos(math.radians(a[0])))

    def clear_path(self) -> None:
        """Clear GNSS vessel track, not operator waypoints."""
        self.track.clear()
        self.redraw()

    def screen_to_geo(self, screen_x: float, screen_y: float) -> tuple[float, float]:
        cx, cy = mercator(self.latitude, self.longitude, self.zoom)
        return inverse_mercator(cx + screen_x - self.winfo_width() / 2,
                                cy + screen_y - self.winfo_height() / 2,
                                self.zoom)

    def add_waypoint(self, latitude: float, longitude: float) -> int:
        n = self.waypoints.add(latitude, longitude)
        self.redraw()
        self._notify_waypoints('ADD', self.waypoints.points[-1])
        return n

    def replace_waypoints(self, points: list[tuple[float, float]], *, fit: bool = True) -> None:
        """Commit a fully validated route in one operation; do not emit 1000 UI events."""
        validated = WaypointList(max_points=self.waypoints.max_points)
        for lat, lon in points:
            validated.add(lat, lon)
        if not validated.points:
            raise ValueError('적어도 하나의 좌표가 필요합니다.')
        self.waypoints.points = validated.points
        if fit:
            self.fit_waypoints()
        self.redraw()
        self._notify_waypoints('REPLACE', None)

    def fit_waypoints(self) -> None:
        """Fit operator route within currently visible map, without changing GPS track."""
        pts = self.waypoints.points
        if not pts:
            return
        width = max(180, self.winfo_width() - 80)
        height = max(160, self.winfo_height() - 90)
        zoom = self.zoom
        center_x = center_y = 0.0
        for candidate in range(21, 2, -1):
            xs, ys = zip(*(mercator(lat, lon, candidate) for lat, lon in pts))
            if max(xs)-min(xs) <= width and max(ys)-min(ys) <= height:
                zoom = candidate
                center_x, center_y = (min(xs)+max(xs))/2, (min(ys)+max(ys))/2
                break
        else:
            xs, ys = zip(*(mercator(lat, lon, 3) for lat, lon in pts))
            zoom=3
            center_x, center_y=(min(xs)+max(xs))/2,(min(ys)+max(ys))/2
        self.zoom=zoom
        self.latitude, self.longitude = inverse_mercator(center_x, center_y, zoom)
        self.follow=False
        # Preserve adjacent/other-zoom tiles in small LRU cache.

    def undo_waypoint(self) -> None:
        removed = self.waypoints.undo()
        if removed is not None:
            self.redraw()
            self._notify_waypoints('UNDO', removed)

    def clear_waypoints(self) -> None:
        if self.waypoints.clear():
            self.redraw()
            self._notify_waypoints('CLEAR', None)

    def _notify_waypoints(self, action, changed):
        if self.on_waypoint_change is not None:
            self.on_waypoint_change(action, list(self.waypoints.points), changed)

    def _drag_start(self, event: tk.Event) -> None:
        self._drag_origin = (event.x, event.y)
        self._drag_initial = (event.x, event.y)
        self._dragged = False

    def _drag_motion(self, event: tk.Event) -> None:
        if self._drag_origin is None:
            return
        if (self._drag_initial is not None and
                abs(event.x - self._drag_initial[0]) +
                abs(event.y - self._drag_initial[1]) > 5):
            self._dragged = True
        dx = event.x - self._drag_origin[0]
        dy = event.y - self._drag_origin[1]
        if dx == 0 and dy == 0:
            return
        self._drag_origin = (event.x, event.y)
        x, y = mercator(self.latitude, self.longitude, self.zoom)
        self.latitude, self.longitude = inverse_mercator(x - dx, y - dy, self.zoom)
        self.follow = False
        self.redraw()

    def _drag_end(self, event: tk.Event) -> None:
        self._drag_origin = None
        if self._dragged:
            self._dragged = False
            return
        if self._pending_click_id is not None:
            try: self.after_cancel(self._pending_click_id)
            except ValueError: pass
        # Delay separates single-click (point) from double-click (follow).
        self._pending_click_id = self.after(240, self._commit_click, event.x, event.y)

    def _commit_click(self, x: int, y: int) -> None:
        self._pending_click_id = None
        try:
            self.add_waypoint(*self.screen_to_geo(x, y))
        except ValueError:
            pass  # latitude outside supported Web Mercator range

    def _double_click(self, event: tk.Event) -> None:
        if self._pending_click_id is not None:
            self.after_cancel(self._pending_click_id)
            self._pending_click_id = None
        self._dragged = True
        self.set_follow(True)

    def _mouse_wheel(self, event: tk.Event) -> None:
        self.set_zoom(self.zoom + (1 if event.delta > 0 else -1))

    def _schedule_redraw(self) -> None:
        """Coalesce rapid GNSS updates; control/telemetry Tk callbacks remain responsive."""
        if not self._redraw_pending:
            self._redraw_pending = True
            self.after(75, self._scheduled_redraw)

    def _scheduled_redraw(self) -> None:
        self._redraw_pending = False
        if self._map_alive and self.winfo_exists():
            self.redraw()

    def _tile_worker(self) -> None:
        """Keep-alive + 2 workers; only tiles within the currently visible viewport."""
        with requests.Session() as session:
            while self._map_alive:
                try:
                    _, _, key = self._jobs.get(timeout=.5)
                except queue.Empty:
                    continue
                if key not in self._wanted:
                    self._requested.discard(key)
                    continue
                z, x, y = key
                target = self._cache_dir / str(z) / str(x) / f'{y}.png'
                try:
                    has_cache = target.is_file() and target.stat().st_size > 100
                    # Cache for at least seven days, as required by OSM raster tile policy.
                    if has_cache and time.time() - target.stat().st_mtime < 7 * 86400:
                        self._results.put((key, target))
                        continue
                    headers = {'User-Agent': 'USVManualControl/3.4.2 (KIOST USV research operator)',
                               'Accept': 'image/png'}
                    if has_cache:
                        headers['If-Modified-Since'] = formatdate(target.stat().st_mtime, usegmt=True)
                    response = session.get(f'https://tile.openstreetmap.org/{z}/{x}/{y}.png',
                                           headers=headers, timeout=(2.5, 4.0))
                    if response.status_code == 304 and has_cache:
                        target.touch()  # refresh the minimum 7-day freshness window
                    else:
                        response.raise_for_status()
                        content = response.content
                        if not content.startswith(b'\x89PNG\r\n\x1a\n'):
                            raise ValueError('invalid map tile')
                        target.parent.mkdir(parents=True, exist_ok=True)
                        # Atomic replacement prevents another thread from seeing partial PNGs.
                        temp = target.with_name(target.stem + '.part' + str(threading.get_ident()))
                        temp.write_bytes(content)
                        temp.replace(target)
                    self._results.put((key, target))
                except (requests.RequestException, OSError, ValueError):
                    # Existing chart remains usable when internet is unavailable.
                    self._results.put((key, target if target.is_file() else None))

    def _process_tiles(self) -> None:
        if not self._map_alive:
            return
        changed = False
        for _ in range(20):
            try:
                key, path = self._results.get_nowait()
            except queue.Empty:
                break
            if path:
                if key in self._wanted:
                    try:
                        self._images[key] = tk.PhotoImage(master=self, file=str(path))
                        self._images.move_to_end(key)
                        while len(self._images) > self._image_cache_limit:
                            self._images.popitem(last=False)
                        self._failed.pop(key, None)
                        changed = True
                    except tk.TclError:
                        self._failed[key] = time.monotonic() + 15.0
            else:
                self._failed[key] = time.monotonic() + 15.0
            self._requested.discard(key)
        if changed:
            self.redraw()
        self.after(80, self._process_tiles)

    def geo_to_screen(self, latitude: float, longitude: float) -> tuple[float, float]:
        center_x, center_y = mercator(self.latitude, self.longitude, self.zoom)
        x, y = mercator(latitude, longitude, self.zoom)
        world = TILE * (2 ** self.zoom)
        if x - center_x > world / 2:
            x -= world
        elif x - center_x < -world / 2:
            x += world
        return (self.winfo_width() / 2 + x - center_x,
                self.winfo_height() / 2 + y - center_y)

    def redraw(self) -> None:
        if not self.winfo_exists():
            return
        width = max(100, self.winfo_width())
        height = max(100, self.winfo_height())
        self.delete('all')
        center_x, center_y = mercator(self.latitude, self.longitude, self.zoom)
        # OSM native tiles normally stop at z=19.  Zoom 20/21 magnifies
        # existing z19 tiles locally rather than requesting nonexistent z20/21.
        source_zoom=min(19,self.zoom)
        factor=2**(self.zoom-source_zoom)
        source_tile_px=TILE*factor
        start_x=int(math.floor((center_x-width/2)/source_tile_px))
        end_x=int(math.floor((center_x+width/2)/source_tile_px))
        start_y=int(math.floor((center_y-height/2)/source_tile_px))
        end_y=int(math.floor((center_y+height/2)/source_tile_px))
        tiles_per_side=2**source_zoom
        wanted=set()
        displayed=set()
        for ty in range(start_y,end_y+1):
            if not 0 <= ty < tiles_per_side:
                continue
            for tx in range(start_x,end_x+1):
                key=(source_zoom,tx%tiles_per_side,ty)
                wanted.add(key)
                sx=round(width/2+tx*source_tile_px-center_x)
                sy=round(height/2+ty*source_tile_px-center_y)
                if key in self._images:
                    self._images.move_to_end(key)
                    if factor==1:
                        display_img=self._images[key]
                    else:
                        # Only a handful of magnified viewport tiles are held.
                        if not hasattr(self,'_magnified'):
                            self._magnified={}
                        cache_key=(key,factor)
                        display_img=self._magnified.get(cache_key)
                        if display_img is None:
                            display_img=self._images[key].zoom(factor,factor)
                            self._magnified[cache_key]=display_img
                            if len(self._magnified)>10:
                                self._magnified.pop(next(iter(self._magnified)))
                    displayed.add(key)
                    self.create_image(sx,sy,image=display_img,anchor='nw')
                else:
                    self.create_rectangle(sx,sy,sx+source_tile_px,sy+source_tile_px,
                        fill='#e5eef2' if (tx+ty)%2 else '#edf3f5',outline='#ced9df')
        self._wanted=wanted
        # Keep cache bounded independently of zoom and follow updates.
        if hasattr(self,'_magnified'):
            for k in list(self._magnified):
                if k[1]!=factor or k[0] not in displayed:
                    self._magnified.pop(k,None)
        # Import overlays are kept below GNSS track, route and vessel markers.
        self._draw_chart(width, height, center_x, center_y)
        # Visible tiles nearest map center first. Avoid accumulating obsolete pan/zoom jobs.
        now = time.monotonic()
        center_tile_x=int(center_x//source_tile_px)%tiles_per_side
        center_tile_y=int(center_y//source_tile_px)
        def priority(key):
            dx=abs(key[1]-center_tile_x)
            dx=min(dx,tiles_per_side-dx)
            return dx+abs(key[2]-center_tile_y)
        for key in sorted(wanted, key=priority):
            if (key not in self._images and key not in self._requested
                    and self._failed.get(key, 0.0) <= now):
                self._requested.add(key)
                self._tile_job_counter += 1
                self._jobs.put((priority(key), self._tile_job_counter, key))
        if self.track:
            coords = self.track.visible_screen_points(self.geo_to_screen)
            if len(coords) >= 4:
                self.create_line(*coords, fill='#2563eb', width=3, smooth=False)
        # Operator route: red compact markers and a high-contrast thin polyline. Display/log ONLY;
        # clicking never sends waypoint navigation commands to the vessel.
        wp_screen = [self.geo_to_screen(lat, lon) for lat, lon in self.waypoints.points]
        if len(wp_screen) > 1:
            flat = [item for xy in wp_screen for item in xy]
            self.create_line(*flat, fill='#ffffff', width=4, smooth=False,
                             tags=('operator_route',))
            self.create_line(*flat, fill='#e11d48', width=2, smooth=False,
                             tags=('operator_route',))
        for i, (x, y) in enumerate(wp_screen, 1):
            if -28 < x < width + 28 and -28 < y < height + 28:
                self.create_oval(x - 5, y - 5, x + 5, y + 5,
                                 fill='#ff1744', outline='white', width=1,
                                 tags=('operator_route',))
                self.create_text(x + 9, y - 9, text=str(i), fill='#a80024',
                                 anchor='sw', font=('맑은 고딕', 8, 'bold'),
                                 tags=('operator_route',))
        if self.position:
            px, py = self.geo_to_screen(*self.position)
            if self.yaw is not None and math.isfinite(self.yaw):
                yaw = self.yaw
                angle = math.radians(yaw)
                ux, uy = math.sin(angle), -math.cos(angle)
                rx, ry = -uy, ux
                polygon = []
                # Compact pointer (~60% of v3.5.1); true heading remains unmodified.
                for fwd, right in ((14, 0), (-8, 7), (-5, 0), (-8, -7)):
                    polygon.extend((px + ux * fwd + rx * right,
                                    py + uy * fwd + ry * right))
                self.create_oval(px - 15, py - 15, px + 15, py + 15,
                                 fill='#f8fafc', outline='#2563eb', width=2)
                self.create_polygon(*polygon, fill='#ef4444', outline='#7f1d1d', width=2)
                title = f'플랫폼 / {yaw:.3f}°'
            else:
                # No INS: do NOT depict the vessel pointing north by inventing 0°.
                self.create_oval(px - 9, py - 9, px + 9, py + 9,
                                 fill='#f97316', outline='#ffffff', width=2)
                title = '플랫폼 / Yaw 미수신'
            self.create_text(px, py + 25, text=title,
                             font=('맑은 고딕', 10, 'bold'), fill='#0f172a')
        else:
            self.create_text(width / 2, height / 2,
                             text='GNSS 수신 대기\n지도는 서버에서 GPS 수신 후 위치를 표시합니다.',
                             justify='center', font=('맑은 고딕', 12, 'bold'),
                             fill='#64748b')
        if self.position and self.chart is None and not any(k in self._images for k in wanted):
            self.create_text(width / 2, height - 52,
                             text='지도 타일 연결 불가 · 좌표/선수 방향만 표시 중',
                             fill='#64748b', font=('맑은 고딕', 9))
        self.create_rectangle(8, 8, 225, 34, fill='#ffffff', outline='#cbd5e1')
        self.create_text(16, 21, anchor='w', fill='#334155', font=('Consolas', 10),
                         text=f'ZOOM {self.zoom:02}  |  {"GPS FOLLOW" if self.follow else "FREE PAN"}')
        if self.chart_error:
            self.create_text(width/2,height-45,
                             text='해도 렌더링 실패: '+self.chart_error[:90],
                             fill='#b91c1c',font=('맑은 고딕',10,'bold'))
        footer = ('해도: ' + self.chart.label + ' (좌표계: ' + self.chart.crs + ')'
                  if self.chart is not None else
                  '© OpenStreetMap contributors · 지도 타일 인터넷/캐시 필요')
        self.create_text(8, height - 11, anchor='w', fill='#334155',
                         font=('맑은 고딕', 8), text=footer)
        self.create_rectangle(8, 37, 260, 58, fill='#ffffff', outline='#cbd5e1')
        self.create_text(16, 47, anchor='w', fill='#334155', font=('Consolas', 9),
                         text=f'GPS TRACK  {len(self.track):,} pts  /  60 min MAX')

    def use_chart(self, chart: RasterChart | VectorChart | None) -> None:
        """Switch OSM/local chart, preserving both route and GNSS history."""
        self.chart = chart
        self._chart_ready = None
        self._chart_photo = None
        self._chart_pending = None
        self.chart_error = None
        if chart is not None:
            self.latitude, self.longitude = chart.center
            self.follow = False  # allow examining loaded chart before GPS-follow
        self.redraw()

    def _draw_chart(self, width:int, height:int, cx:float, cy:float) -> None:
        if self.chart is None:
            return
        chart_id=(str(self.chart.path),self.chart.crs)
        meta=self._chart_ready
        if meta and meta[0]==chart_id and meta[1]==self.zoom:
            _,_,old_cx,old_cy,old_w,old_h=meta
            if width==old_w and height==old_h:
                dx=old_cx-cx; dy=old_cy-cy
                if abs(dx)<=self._chart_margin and abs(dy)<=self._chart_margin:
                    if self._chart_photo is not None:
                        self.create_image(width/2+dx,height/2+dy,
                                          image=self._chart_photo,anchor='center',tags='loaded_chart')
                    return
        task=(chart_id,self.zoom,cx,cy,width,height,self.chart)
        if self._chart_pending is None or self._chart_pending[:2]!=task[:2] or (
                abs(self._chart_pending[2]-cx)>128 or abs(self._chart_pending[3]-cy)>128):
            try:
                while True: self._chart_jobs.get_nowait()
            except queue.Empty:
                pass
            try:
                self._chart_jobs.put_nowait(task)
                self._chart_pending=task
            except queue.Full:
                pass
        # Display a previous overlay temporarily while a new chart viewport renders.
        if meta and meta[0]==chart_id and meta[1]==self.zoom and self._chart_photo is not None:
            _,_,old_cx,old_cy,_,_=meta
            self.create_image(width/2+old_cx-cx,height/2+old_cy-cy,
                              image=self._chart_photo,anchor='center',tags='loaded_chart')

    def _draw_vector_chart(self,width,height):
        if not isinstance(self.chart,VectorChart): return
        drawn=0
        for line in self.chart.lines:
            if drawn>12_000: break
            pts=[self.geo_to_screen(*point) for point in line]
            if not pts: continue
            min_x=min(p[0] for p in pts); max_x=max(p[0] for p in pts)
            min_y=min(p[1] for p in pts); max_y=max(p[1] for p in pts)
            if max_x < -25 or min_x > width+25 or max_y < -25 or min_y > height+25:
                continue
            if len(pts)==1:
                x,y=pts[0]
                self.create_oval(x-2,y-2,x+2,y+2,fill='#0e7490',outline='')
            else:
                # Limit long polylines for Tk responsiveness.
                step=max(1,len(pts)//2000)
                sampled=pts[::step]
                if sampled[-1]!=pts[-1]: sampled.append(pts[-1])
                coords=[v for pair in sampled for v in pair]
                self.create_line(*coords,fill='#0e7490',width=1.5,
                                 tags=('loaded_chart',))
            drawn+=1

    def _chart_worker(self):
        """Pillow projection work never blocks GUI's 10 Hz control/telemetry loop."""
        while self._map_alive:
            try: task=self._chart_jobs.get(timeout=.5)
            except queue.Empty: continue
            chart_id,zoom,cx,cy,w,h,chart=task
            try:
                m=self._chart_margin
                renderer=render_vector if isinstance(chart,VectorChart) else render_raster
                raster=renderer(chart,zoom,cx,cy,w+2*m,h+2*m)
                self._chart_results.put((task,raster,None))
            except Exception as exc:
                self._chart_results.put((task,None,str(exc)))

    def _process_chart(self):
        if not self._map_alive: return
        try:
            from PIL import ImageTk
            while True:
                task,im,err=self._chart_results.get_nowait()
                chart_id,zoom,cx,cy,w,h,_=task
                if (self.chart is None or not isinstance(self.chart,RasterChart) or
                      chart_id!=(str(self.chart.path),self.chart.crs) or zoom!=self.zoom):
                    continue
                self._chart_pending=None
                if err:
                    self.chart_error=err
                    self.redraw()
                    continue
                self.chart_error=None
                self._chart_photo=ImageTk.PhotoImage(im,master=self) if im else None
                self._chart_ready=(chart_id,zoom,cx,cy,w,h)
                self.redraw()
        except queue.Empty:
            pass
        except ImportError:
            pass
        self.after(180,self._process_chart)

    def destroy(self) -> None:
        self._map_alive = False
        if self._pending_click_id is not None:
            self.after_cancel(self._pending_click_id)
            self._pending_click_id = None
        super().destroy()
