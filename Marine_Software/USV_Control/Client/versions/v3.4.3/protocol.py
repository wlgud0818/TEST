"""Navigation_V2 byte-for-byte compatible TCP framing, network big-endian."""
from dataclasses import dataclass
import struct

HEAD = b'\xff\xff\x7e'
TAIL = b'\xff\xff\xfe\x0d\x0a'
CMD_LEN = 47
STATE_LEN = 55
PRECISION_LEN = 30  # B2: HEADER+opcode + double lat + double lon + float SOG + fix + tail

@dataclass(frozen=True)
class Command:
    mode: int
    surge: int = 0
    sway: int = 0
    yaw_rate: int = 0
    reference_yaw: float = 0.
    relay: bool = False
    esc: bool = False
    limit: int = 0
    gain: int = 0
    wp_active: bool = False


def parse_command(data: bytes) -> Command:
    if len(data) != CMD_LEN or data[:3] != HEAD or data[-5:] != TAIL:
        raise ValueError('Invalid 47-byte command frame')
    op = data[3]
    if op not in (0, 1):
        raise ValueError(f'Unsupported Manual-only command: {op:#x}')
    surge, sway, yaw_rate = struct.unpack_from('>iii', data, 4)
    ref_yaw = struct.unpack_from('>f', data, 16)[0]
    limit, gain = struct.unpack_from('>ii', data, 23)
    return Command(op, surge, sway, yaw_rate, ref_yaw, data[21] == 1, data[22] == 1, limit, gain, data[20] == 2)


class CommandFramer:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, chunk: bytes) -> list[Command]:
        self.buffer.extend(chunk)
        out = []
        while True:
            p = self.buffer.find(HEAD)
            if p < 0:
                if len(self.buffer) > 2:
                    del self.buffer[:-2]
                break
            if p:
                del self.buffer[:p]
            if len(self.buffer) < CMD_LEN:
                break
            candidate = bytes(self.buffer[:CMD_LEN])
            try:
                out.append(parse_command(candidate))
                del self.buffer[:CMD_LEN]
            except ValueError:
                del self.buffer[0]
        return out


def encode_status(latitude=0., longitude=0., speed=0., yaw=0., pitch=0., roll=0.,
                  rpm=0., voltage=0., current=0., temp_esc=0., battery_current=0.,
                  valid=0, current_wp=0) -> bytes:
    vals = (latitude, longitude, speed, yaw, pitch, roll, rpm, voltage, current,
            temp_esc, battery_current)
    data = HEAD + b'\xb1' + struct.pack('>11f', *vals) + bytes((valid & 255, current_wp & 255)) + TAIL
    assert len(data) == STATE_LEN
    return data


def encode_precise_position(latitude: float, longitude: float, speed: float, valid: int) -> bytes:
    """Optional B2 companion to unchanged 55-byte B1 status.

    Retains NMEA latitude/longitude's double precision; never derives a
    more precise value from previously quantized 32-bit telemetry.
    """
    import math
    if not all(math.isfinite(x) for x in (latitude, longitude, speed)):
        raise ValueError('non-finite GNSS position')
    if not (-90 <= latitude <= 90 and -180 <= longitude <= 180):
        raise ValueError('out-of-range GNSS position')
    return HEAD + b'\xb2' + struct.pack('>ddfB', latitude, longitude, speed, valid & 255) + TAIL
