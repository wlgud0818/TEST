"""GNSS / VectorNav sentence decoding based on Navigation_V2's Data_gps()."""
from dataclasses import dataclass

@dataclass
class Navigation:
    latitude: float = 0.
    longitude: float = 0.
    speed: float = 0.  # RMC knots, same as source C#
    yaw: float = 0.
    pitch: float = 0.
    roll: float = 0.
    valid: int = 0  # ASCII 'A' or 'V', as originally transmitted


def degree_minutes(text: str, hemi: str) -> float:
    val = float(text)
    deg = int(val // 100)
    out = deg + (val - deg * 100) / 60
    return -out if hemi.upper() in ('S', 'W') else out


def update_nav(nav: Navigation, line: str) -> bool:
    fields = line.strip().split('*', 1)[0].split(',')
    if not fields: return False
    if fields[0] in ('$GPRMC', '$GNRMC') and len(fields) >= 8:
        try:
            v = fields[2]
            nav.valid = ord(v[0]) if v else 0
            # Don't use invalid fix as a new position.
            if v == 'A' and fields[3] and fields[5]:
                nav.latitude = degree_minutes(fields[3], fields[4])
                nav.longitude = degree_minutes(fields[5], fields[6])
            nav.speed = float(fields[7]) if fields[7] else 0.
            return True
        except (ValueError, IndexError): return False
    if fields[0] == '$VNINS' and len(fields) >= 7:
        try:
            nav.yaw, nav.pitch, nav.roll = map(float, fields[4:7])
            return True
        except ValueError: return False
    return False
