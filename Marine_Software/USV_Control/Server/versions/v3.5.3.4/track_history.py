"""Lightweight one-hour GNSS track with bounded memory and display thinning."""
from __future__ import annotations
from collections import deque
import math
import time

TRACK_SECONDS = 3600.0
MAX_TRACK_POINTS = 72_000  # 1 h @ 20 Hz; one-hour window is the primary bound.
MIN_DISTANCE_M = 1.0
STATIONARY_SAMPLE_SECONDS = 4.0
MAX_DRAW_POINTS = 4_000


class TrackHistory:
    def __init__(self, *, duration_s=TRACK_SECONDS, max_points=MAX_TRACK_POINTS,
                 min_distance_m=MIN_DISTANCE_M):
        self.duration_s = float(duration_s)
        self.points = deque(maxlen=int(max_points))  # (monotonic time, lat,lon)
        self.min_distance_m = float(min_distance_m)

    def __len__(self):
        return len(self.points)

    @staticmethod
    def distance_m(a, b):
        return math.hypot((a[0]-b[0])*111_000,
                          (a[1]-b[1])*111_000*math.cos(math.radians((a[0]+b[0])/2)))

    def append(self, lat: float, lon: float, *, now: float | None = None) -> bool:
        if (not math.isfinite(lat) or not math.isfinite(lon) or not (-90<=lat<=90)
                or not (-180<=lon<=180) or (lat==0 and lon==0)):
            return False
        t=time.monotonic() if now is None else float(now)
        while self.points and t-self.points[0][0] > self.duration_s:
            self.points.popleft()
        if self.points:
            last_t, last_lat, last_lon = self.points[-1]
            if (self.distance_m((lat,lon),(last_lat,last_lon)) <= self.min_distance_m
                    and (t-last_t) < STATIONARY_SAMPLE_SECONDS):
                return False
        self.points.append((t,lat,lon))
        return True

    def clear(self):
        self.points.clear()

    def visible_screen_points(self, geo_to_screen, *, max_points=MAX_DRAW_POINTS):
        """Decimate full history to <= max_points without altering the stored track.

        Screen-space suppression prevents thousands of subpixel segments. Endpoint
        preservation ensures that the most recent GNSS location is always shown.
        """
        n=len(self.points)
        if not n:
            return []
        stride=max(1, math.ceil(n/max(2,max_points)))
        visible=[]
        last=None
        for i,(_,lat,lon) in enumerate(self.points):
            if i % stride and i != n-1:
                continue
            x,y=geo_to_screen(lat,lon)
            if (last is None or math.hypot(x-last[0],y-last[1])>=1.5 or i==n-1):
                visible.extend((x,y))
                last=(x,y)
        return visible
