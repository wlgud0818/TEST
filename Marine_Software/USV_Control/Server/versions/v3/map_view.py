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
from pathlib import Path
import queue
import threading
import tkinter as tk
import urllib.request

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
        self.path: list[tuple[float, float]] = []  # GNSS vessel track (blue)
        self.waypoints = WaypointList()  # manual map clicks, orange; NOT WP autopilot
        self.on_waypoint_change = on_waypoint_change
        self._pending_click_id: str | None = None
        self._dragged = False
        self._drag_initial: tuple[int, int] | None = None
        self._images: dict[tuple[int, int, int], tk.PhotoImage] = {}
        self._wanted: set[tuple[int, int, int]] = set()
        self._requested: set[tuple[int, int, int]] = set()
        self._failed: set[tuple[int, int, int]] = set()
        self._jobs: queue.Queue = queue.Queue()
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
        self._worker = threading.Thread(target=self._tile_worker, daemon=True)
        self._worker.start()
        self.after(180, self._process_tiles)

    def set_follow(self, enabled: bool) -> None:
        self.follow = bool(enabled)
        if enabled and self.position:
            self.latitude, self.longitude = self.position
        self.redraw()

    def set_zoom(self, zoom: int) -> None:
        self.zoom = max(3, min(19, int(zoom)))
        self._images.clear()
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
        # Track at most 300 points, thinning duplicates (< approximately 1 m).
        if not self.path or self._distance_m(self.path[-1], self.position) > 1:
            self.path.append(self.position)
            del self.path[:-300]
        self.redraw()

    @staticmethod
    def _distance_m(a: tuple[float, float], b: tuple[float, float]) -> float:
        return math.hypot((a[0] - b[0]) * 111_000,
                          (a[1] - b[1]) * 111_000 * math.cos(math.radians(a[0])))

    def clear_path(self) -> None:
        """Clear GNSS vessel track, not operator waypoints."""
        self.path.clear()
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

    def _tile_worker(self) -> None:
        while self._map_alive:
            try:
                key = self._jobs.get(timeout=0.5)
            except queue.Empty:
                continue
            if key not in self._wanted:
                self._requested.discard(key)
                continue
            z, x, y = key
            target = self._cache_dir / str(z) / str(x) / f'{y}.png'
            if target.is_file() and target.stat().st_size > 100:
                self._results.put((key, target))
                continue
            try:
                request = urllib.request.Request(
                    f'https://tile.openstreetmap.org/{z}/{x}/{y}.png',
                    headers={'User-Agent': 'USVManualControl/2.0 (local research navigation GUI)',
                             'Accept': 'image/png'})
                with urllib.request.urlopen(request, timeout=2.5) as response:
                    content = response.read(512_000)
                if not content.startswith(b'\x89PNG\r\n\x1a\n'):
                    raise ValueError('invalid map tile')
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(content)
                self._results.put((key, target))
            except (OSError, ValueError):
                self._results.put((key, None))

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
                        changed = True
                    except tk.TclError:
                        self._failed.add(key)
            else:
                self._failed.add(key)
        if changed:
            self.redraw()
        self.after(180, self._process_tiles)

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
        start_x = int(math.floor((center_x - width / 2) / TILE))
        end_x = int(math.floor((center_x + width / 2) / TILE))
        start_y = int(math.floor((center_y - height / 2) / TILE))
        end_y = int(math.floor((center_y + height / 2) / TILE))
        tiles_per_side = 2 ** self.zoom
        wanted: set[tuple[int, int, int]] = set()
        for ty in range(start_y, end_y + 1):
            if not 0 <= ty < tiles_per_side:
                continue
            for tx in range(start_x, end_x + 1):
                wrapped = tx % tiles_per_side
                key = (self.zoom, wrapped, ty)
                wanted.add(key)
                sx = round(width / 2 + tx * TILE - center_x)
                sy = round(height / 2 + ty * TILE - center_y)
                if key in self._images:
                    self.create_image(sx, sy, image=self._images[key], anchor='nw')
                else:
                    self.create_rectangle(sx, sy, sx + TILE, sy + TILE,
                                          fill='#e5eef2' if (tx + ty) % 2 else '#edf3f5',
                                          outline='#ced9df')
        self._wanted = wanted
        for key in wanted:
            if key not in self._images and key not in self._requested and key not in self._failed:
                self._requested.add(key)
                self._jobs.put(key)
        # Retain only images for the current viewport to minimize RAM.
        self._images = {k: v for k, v in self._images.items() if k in wanted}
        if self.path:
            coords = []
            for lat, lon in self.path:
                x, y = self.geo_to_screen(lat, lon)
                coords.extend((x, y))
            if len(coords) >= 4:
                self.create_line(*coords, fill='#2563eb', width=3, smooth=False)
        # Operator route: orange segments/numbered markers. Display/log ONLY;
        # clicking never sends waypoint navigation commands to the vessel.
        wp_screen = [self.geo_to_screen(lat, lon) for lat, lon in self.waypoints.points]
        if len(wp_screen) > 1:
            flat = [item for xy in wp_screen for item in xy]
            self.create_line(*flat, fill='#ffffff', width=7, smooth=False,
                             tags=('operator_route',))
            self.create_line(*flat, fill='#f97316', width=4, smooth=False,
                             tags=('operator_route',))
        for i, (x, y) in enumerate(wp_screen, 1):
            if -28 < x < width + 28 and -28 < y < height + 28:
                self.create_oval(x - 12, y - 12, x + 12, y + 12,
                                 fill='#f97316', outline='white', width=2,
                                 tags=('operator_route',))
                self.create_text(x, y, text=str(i), fill='#ffffff',
                                 font=('맑은 고딕', 9, 'bold'),
                                 tags=('operator_route',))
        if self.position:
            px, py = self.geo_to_screen(*self.position)
            yaw = self.yaw or 0.0
            angle = math.radians(yaw)
            # Boat polygon: bow 21px ahead, stern 15px behind, half-beam 10px.
            ux, uy = math.sin(angle), -math.cos(angle)
            rx, ry = -uy, ux
            polygon = []
            for fwd, right in ((23, 0), (-12, 11), (-8, 0), (-12, -11)):
                polygon.extend((px + ux * fwd + rx * right,
                                py + uy * fwd + ry * right))
            self.create_oval(px - 23, py - 23, px + 23, py + 23,
                             fill='#f8fafc', outline='#2563eb', width=2)
            self.create_polygon(*polygon, fill='#ef4444', outline='#7f1d1d', width=2)
            self.create_text(px, py + 38, text=f'플랫폼 / {yaw:.1f}°',
                             font=('맑은 고딕', 10, 'bold'), fill='#0f172a')
        else:
            self.create_text(width / 2, height / 2,
                             text='GNSS 수신 대기\n지도는 서버에서 GPS 수신 후 위치를 표시합니다.',
                             justify='center', font=('맑은 고딕', 12, 'bold'),
                             fill='#64748b')
        if self.position and not any(k in self._images for k in wanted):
            self.create_text(width / 2, height - 52,
                             text='지도 타일 연결 불가 · 좌표/선수 방향만 표시 중',
                             fill='#64748b', font=('맑은 고딕', 9))
        self.create_rectangle(8, 8, 225, 34, fill='#ffffff', outline='#cbd5e1')
        self.create_text(16, 21, anchor='w', fill='#334155', font=('Consolas', 10),
                         text=f'ZOOM {self.zoom:02}  |  {"GPS FOLLOW" if self.follow else "FREE PAN"}')
        self.create_text(8, height - 11, anchor='w', fill='#334155',
                         font=('맑은 고딕', 8),
                         text='© OpenStreetMap contributors · 지도 타일 인터넷/캐시 필요')

    def destroy(self) -> None:
        self._map_alive = False
        if self._pending_click_id is not None:
            self.after_cancel(self._pending_click_id)
            self._pending_click_id = None
        super().destroy()
