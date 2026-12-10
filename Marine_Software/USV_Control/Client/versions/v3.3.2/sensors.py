"""NMEA RMC and VectorNav INS decoder for the 55-byte legacy status packet.

COM5/INS accepts RMC and $VNINS. COM10/GPS accepts RMC only; other
NMEA messages are ignored by the receiver. No GPS mode sends a no-fix
status rather than treating 0,0 coordinates as a measured position.
"""
from dataclasses import dataclass


@dataclass
class Navigation:
    latitude: float = 0.
    longitude: float = 0.
    speed: float = 0.  # RMC speed-over-ground (knots), unchanged from C#
    yaw: float = 0.
    pitch: float = 0.
    roll: float = 0.
    valid: int = 0   # 'A' (valid), 'V' (void), or 0 (not received)
    has_rmc: bool = False
    has_ins: bool = False


def degree_minutes(text: str, hemi: str) -> float:
    if not text or hemi.upper() not in ('N', 'S', 'E', 'W'):
        raise ValueError('invalid NMEA coordinate')
    v = float(text)
    deg = int(v // 100)
    minute = v - deg * 100
    if minute < 0 or minute >= 60:
        raise ValueError('invalid NMEA minutes')
    value = deg + minute / 60.0
    return -value if hemi.upper() in ('S', 'W') else value


def is_rmc(line: str) -> bool:
    """Recognize talker-prefixed RMC ($GPRMC/$GNRMC/$GARMC/etc.)."""
    label = line.partition(',')[0].strip().upper()
    return len(label) == 6 and label.startswith('$') and label[3:] == 'RMC'


def update_nav(nav: Navigation, line: str, *, allow_ins: bool = True) -> bool:
    fields = line.strip().split('*', 1)[0].split(',')
    if not fields:
        return False
    if is_rmc(line) and len(fields) >= 8:
        try:
            validity = fields[2].upper()
            if validity not in ('A', 'V'):
                return False
            # Parse into temporaries so a malformed coordinate never corrupts
            # the last valid fix or the validity flag.
            lat = lon = None
            if validity == 'A':
                if len(fields) <= 6:
                    return False
                lat = degree_minutes(fields[3], fields[4])
                lon = degree_minutes(fields[5], fields[6])
                if not (-90 <= lat <= 90 and -180 <= lon <= 180):
                    return False
            speed = float(fields[7]) if fields[7] else 0.
            if validity == 'A':
                nav.latitude, nav.longitude = lat, lon
            nav.speed = speed
            nav.valid = ord(validity)
            nav.has_rmc = True
            return True
        except (ValueError, IndexError, OverflowError):
            return False
    if allow_ins and fields[0].upper() == '$VNINS' and len(fields) >= 7:
        try:
            yaw, pitch, roll = map(float, fields[4:7])
            nav.yaw, nav.pitch, nav.roll = yaw, pitch, roll
            nav.has_ins = True
            return True
        except (ValueError, IndexError):
            return False
    return False
