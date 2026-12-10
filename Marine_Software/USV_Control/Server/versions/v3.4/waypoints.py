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
