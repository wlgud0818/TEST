"""Operator-entered INS heading correction, server-only.

Raw INS yaw, B1/B2 packets, HYPACK NMEA, and 10 Hz primary log remain
unchanged. The correction is a session-only scalar in degrees:
    corrected = wrap(raw + offset).

The offset is explicitly applied by the operator and is never inferred from
RMC course-over-ground (COG), which is not the ship's heading.
"""
from __future__ import annotations
import math

MAX_OFFSET_DEG = 180.0


def wrap_heading(angle_deg: float) -> float:
    if not math.isfinite(angle_deg):
        raise ValueError('INS 헤딩값이 유효하지 않습니다.')
    return (float(angle_deg) + 180.0) % 360.0 - 180.0


def parse_offset(value: str | float) -> float:
    try:
        number = float(str(value).strip())
    except (TypeError, ValueError) as exc:
        raise ValueError('헤딩 보정값을 숫자(°)로 입력하세요.') from exc
    if not math.isfinite(number) or abs(number) > MAX_OFFSET_DEG:
        raise ValueError('헤딩 보정값은 -180°~+180° 이내여야 합니다.')
    return round(number, 3)


class HeadingCalibration:
    def __init__(self, offset_deg: float = 0.0):
        self.offset_deg = parse_offset(offset_deg)

    def correct(self, raw_deg: float) -> float:
        return wrap_heading(float(raw_deg) + self.offset_deg)

    def apply(self, new_offset: str | float) -> tuple[float, float]:
        """Validate first, then atomically apply. Return old/new offsets."""
        parsed = parse_offset(new_offset)
        old = self.offset_deg
        self.offset_deg = parsed
        return old, parsed
