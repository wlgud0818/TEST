"""10 Hz operator telemetry recording to YYYY-MM-DD/HH-MM-SS/log.txt.

This logger is independent from TCP and Tkinter. It records the latest B1
sample with explicit age and an ordered snapshot of user-selected map points.
It also writes explicit events on waypoint add/undo/clear, preserving history.
"""
from __future__ import annotations

from datetime import datetime
import math
import os
from pathlib import Path
from typing import TextIO


TELEMETRY_FIELDS = (
    'latitude', 'longitude', 'speed', 'yaw', 'pitch', 'roll',
    'thruster_rpm', 'voltage', 'current', 'esc_temperature',
    'battery_current', 'satellites',
)
COLUMNS = ('timestamp', 'record_type', 'connected', 'telemetry_age_s',
           *TELEMETRY_FIELDS, 'waypoint_count', 'waypoints_ordered', 'event')


def default_log_directory() -> Path:
    # Never write to a PyInstaller temporary unpack directory or a Program Files folder.
    home = Path.home()
    documents = home / 'Documents'
    return (documents if documents.is_dir() else home) / 'USV_Manual_Control' / 'logs'


def safe_cell(value: object) -> str:
    if value is None:
        return '--'
    if isinstance(value, float):
        return f'{value:.7f}' if math.isfinite(value) else '--'
    return str(value).replace('\t', ' ').replace('\r', ' ').replace('\n', ' ')


class DataLogger:
    INTERVAL_S = 0.1

    def __init__(self, base_dir: Path | str | None = None) -> None:
        self.base_dir = Path(base_dir) if base_dir is not None else default_log_directory()
        self.path: Path | None = None
        self._file: TextIO | None = None
        self.count = 0
        self.next_due: float | None = None
        self._unflushed = 0

    @property
    def recording(self) -> bool:
        return self._file is not None

    def start(self, now: datetime | None = None, monotonic: float | None = None) -> Path:
        if self.recording:
            raise RuntimeError('이미 로그가 진행 중입니다.')
        from time import monotonic as monotonic_now
        clock = now or datetime.now()
        day_dir = self.base_dir / clock.strftime('%Y-%m-%d')
        base_session = clock.strftime('%H-%M-%S')
        for n in range(10000):
            session_name = base_session if n == 0 else f'{base_session}_{n:03d}'
            session_dir = day_dir / session_name
            try:
                session_dir.mkdir(parents=True, exist_ok=False)
                break
            except FileExistsError:
                continue
        else:
            raise FileExistsError('로그 폴더 고유 이름 생성에 실패했습니다.')
        path = session_dir / 'log.txt'
        try:
            stream = path.open('x', encoding='utf-8', buffering=32768, newline='\n')
            stream.write('# USV MANUAL CONTROL v3 / 10 Hz / UTF-8 / TAB separated\n')
            stream.write('# timestamp: local time (ISO-8601); GNSS values are latest received B1; '
                         'age=seconds since last actual packet\n')
            stream.write('# waypoint coordinates: manual display/log points only; not autonomous navigation\n')
            stream.write('\t'.join(COLUMNS) + '\n')
            stream.flush()
        except Exception:
            try:
                path.unlink(missing_ok=True)
                session_dir.rmdir()
            except OSError:
                pass
            raise
        self.path, self._file = path, stream
        self.next_due = float(monotonic if monotonic is not None else monotonic_now())
        self.count = self._unflushed = 0
        return path

    def _record(self, kind: str, telemetry: object | None, *, connected: bool,
                telemetry_age_s: float | None, ordered_points: list[tuple[float, float]],
                detail: str = '', timestamp: datetime | None = None) -> None:
        if self._file is None:
            return
        moment = timestamp or datetime.now().astimezone()
        data = [moment.isoformat(timespec='milliseconds'), kind,
                '1' if connected else '0', telemetry_age_s]
        for field in TELEMETRY_FIELDS:
            data.append(getattr(telemetry, field, None) if telemetry is not None else None)
        data.extend((len(ordered_points),
                     ';'.join(f'{i:03d}:{lat:.7f},{lon:.7f}'
                              for i, (lat, lon) in enumerate(ordered_points, 1)), detail))
        self._file.write('\t'.join(safe_cell(v) if v != '' else '' for v in data) + '\n')
        self._unflushed += 1
        if self._unflushed >= 10 or kind != 'DATA':
            self._file.flush()
            self._unflushed = 0
        if kind == 'DATA':
            self.count += 1

    def sample_due(self, now_monotonic: float, telemetry: object | None, *,
                   connected: bool, telemetry_age_s: float | None,
                   ordered_points: list[tuple[float, float]],
                   timestamp: datetime | None = None) -> bool:
        """Sample at 10 Hz. Skip missed ticks instead of writing stale bursts."""
        if self._file is None or self.next_due is None or now_monotonic < self.next_due:
            return False
        age = telemetry_age_s
        self._record('DATA', telemetry, connected=connected, telemetry_age_s=age,
                     ordered_points=ordered_points, timestamp=timestamp)
        missed = max(1, int((now_monotonic - self.next_due) / self.INTERVAL_S) + 1)
        self.next_due += missed * self.INTERVAL_S
        return True

    def event(self, detail: str, telemetry: object | None, *, connected: bool,
              telemetry_age_s: float | None, ordered_points: list[tuple[float, float]],
              timestamp: datetime | None = None) -> None:
        self._record('EVENT', telemetry, connected=connected, telemetry_age_s=telemetry_age_s,
                     ordered_points=ordered_points, detail=detail, timestamp=timestamp)

    def stop(self) -> Path | None:
        path = self.path
        stream, self._file = self._file, None
        self.next_due = None
        if stream is not None:
            stream.flush()
            stream.close()
        return path
