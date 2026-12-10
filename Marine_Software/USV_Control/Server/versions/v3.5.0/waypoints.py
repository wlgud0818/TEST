"""Ordered operator-selected map positions (display/logging only, no autopilot)."""
from __future__ import annotations
from dataclasses import dataclass, field
import math


@dataclass
class WaypointList:
    points: list[tuple[float, float]] = field(default_factory=list)
    max_points: int = 1000

    def add(self, latitude: float, longitude: float) -> int:
        lat, lon = float(latitude), float(longitude)
        if not (math.isfinite(lat) and math.isfinite(lon)
                and -85.05112878 <= lat <= 85.05112878
                and -180 <= lon <= 180):
            raise ValueError('유효하지 않은 지도 좌표입니다.')
        if len(self.points) >= self.max_points:
            raise ValueError(f'최대 {self.max_points}개 지점까지 표시할 수 있습니다.')
        self.points.append((lat, lon))
        return len(self.points)

    def undo(self) -> tuple[float, float] | None:
        return self.points.pop() if self.points else None

    def clear(self) -> bool:
        if not self.points:
            return False
        self.points.clear()
        return True

    def serialize(self) -> str:
        """Stable ordered coordinates; no tab/newline, safe in TSV log field."""
        return ';'.join(f'{i:03d}:{lat:.7f},{lon:.7f}'
                        for i, (lat, lon) in enumerate(self.points, 1))


def parse_ordered_coordinates(raw: str, *, max_points: int = 1000) -> list[tuple[float, float]]:
    """Parse `1:latitude,longitude;2:latitude,longitude;...` atomically.

    Indices must be consecutive from 1; validation uses the map's existing
    Web-Mercator/latitude limits. Invalid input never modifies live points.
    """
    if not isinstance(raw, str) or not raw.strip():
        raise ValueError('좌표 입력이 비어 있습니다.')
    entries = [part.strip() for part in raw.strip().strip(';').split(';')]
    if not entries or any(not p for p in entries):
        raise ValueError('좌표 사이에는 세미콜론(;)을 사용하세요.')
    pending = WaypointList(max_points=max_points)
    for expected, segment in enumerate(entries, 1):
        if ':' not in segment:
            raise ValueError(f'{expected}번 좌표: 번호:위도,경도 형식이 아닙니다.')
        index, coordinate = segment.split(':', 1)
        if not index.strip().isdigit() or int(index.strip()) != expected:
            raise ValueError(f'번호가 1부터 연속되어야 합니다. 예상 번호: {expected}')
        parts = coordinate.split(',')
        if len(parts) != 2:
            raise ValueError(f'{expected}번 좌표: 위도,경도를 쉼표(,)로 구분하세요.')
        try:
            pending.add(float(parts[0].strip()), float(parts[1].strip()))
        except (ValueError, OverflowError) as exc:
            raise ValueError(f'{expected}번 좌표가 유효하지 않습니다: {exc}') from exc
    return pending.points
