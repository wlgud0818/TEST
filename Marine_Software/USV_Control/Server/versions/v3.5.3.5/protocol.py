"""Wire protocol faithfully transcribed from HSUV_ROV_control/Form1.cs.

All multibyte values are big-endian on the wire. No target-heading, WP or DP
commands are created. This module has no GUI or third-party dependencies.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import struct

HEADER = b'\xff\xff\x7e'
TRAILER = b'\xff\xff\xfe\x0d\x0a'
MANUAL_COMMAND = 0x01
STOP_COMMAND = 0x00
TELEMETRY_COMMAND = 0xB1
COMMAND_SIZE = 47
TELEMETRY_SIZE = 55
PRECISION_COMMAND = 0xB2
PRECISION_SIZE = 30


def _int32(value: int) -> int:
    value = int(value)
    if not -(2 ** 31) <= value < 2 ** 31:
        raise ValueError('32-bit signed integer overflow')
    return value


def manual_packet(surge: int, sway: int, heading: int,
                  speed_limit: int, speed_gain: int,
                  relay: bool = False, esc: bool = False,
                  reference_yaw: float = 0.0, *, wp_active: bool = False) -> bytes:
    """47-byte opcode 01, identical field offsets to the C# Manual timer.

    Offsets: 0..3 header/opcode; 4..15 3 signed int32 control channels;
    16..19 legacy straight-running yaw-reference float32;
    20 reserved; 21 relay; 22 ESC; 23..26 limit; 27..30 gain;
    31..41 reserved zeros; 42..46 trailer.
    """
    if not math.isfinite(reference_yaw):
        raise ValueError("reference yaw must be finite")
    pkt = (HEADER + bytes([MANUAL_COMMAND]) +
           struct.pack('>iii', _int32(surge), _int32(sway), _int32(heading)) +
           struct.pack('>f', float(reference_yaw)) + bytes([2 if wp_active else 0]) +
           bytes([int(bool(relay)), int(bool(esc))]) +
           struct.pack('>ii', _int32(speed_limit), _int32(speed_gain)) +
           b'\x00' * 11 + TRAILER)
    assert len(pkt) == COMMAND_SIZE
    return pkt


def stop_packet() -> bytes:
    """47-byte opcode 00 stop from the original stop_timer_Tick."""
    pkt = HEADER + bytes([STOP_COMMAND]) + b'\x00' * 38 + TRAILER
    assert len(pkt) == COMMAND_SIZE
    return pkt


@dataclass(frozen=True)
class Telemetry:
    latitude: float
    longitude: float
    speed: float
    yaw: float
    pitch: float
    roll: float
    thruster_rpm: float
    voltage: float
    current: float
    esc_temperature: float
    battery_current: float
    satellites: int
    current_wp: int


def decode_telemetry(frame: bytes) -> Telemetry:
    if (len(frame) != TELEMETRY_SIZE or not frame.startswith(HEADER + bytes([TELEMETRY_COMMAND]))
            or not frame.endswith(TRAILER)):
        raise ValueError('invalid telemetry packet boundary or length')
    values = struct.unpack_from('>11f', frame, 4)
    # Do not reject NaN/Inf here: display "--" while preserving framing.
    return Telemetry(*values, frame[48], frame[49])


@dataclass(frozen=True)
class PrecisePosition:
    latitude: float
    longitude: float
    speed: float
    valid: int


def decode_precise_position(frame: bytes) -> PrecisePosition:
    if (len(frame) != PRECISION_SIZE or frame[:4] != HEADER+bytes([PRECISION_COMMAND])
            or not frame.endswith(TRAILER)):
        raise ValueError('invalid B2 high-precision frame')
    latitude, longitude, speed, valid = struct.unpack_from('>ddfB', frame, 4)
    if not (math.isfinite(latitude) and math.isfinite(longitude) and
            math.isfinite(speed) and -90 <= latitude <= 90 and
            -180 <= longitude <= 180):
        raise ValueError('invalid high-precision coordinates')
    return PrecisePosition(latitude, longitude, speed, valid)


class TelemetryParser:
    """Correctly reassemble TCP stream fragments, coalesced packets, noise.

    The C# receiver read 55 individual bytes, then read an EXTRA 55 bytes,
    losing synchronization. This stateful parser fixes that bug.
    """
    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed_messages(self, data: bytes) -> list[Telemetry | PrecisePosition]:
        """Interleaved legacy B1 and optional double precision B2 on TCP stream."""
        if not data:
            return []
        self._buffer.extend(data)
        found = []
        marker = HEADER
        while True:
            start = self._buffer.find(marker)
            if start < 0:
                if len(self._buffer)>2:
                    del self._buffer[:-2]
                return found
            if start:
                del self._buffer[:start]
            if len(self._buffer)<4:
                return found
            opcode=self._buffer[3]
            frame_size={TELEMETRY_COMMAND: TELEMETRY_SIZE,
                        PRECISION_COMMAND: PRECISION_SIZE}.get(opcode)
            if frame_size is None:
                del self._buffer[0]
                continue
            if len(self._buffer)<frame_size:
                return found
            frame=bytes(self._buffer[:frame_size])
            if frame.endswith(TRAILER):
                try:
                    found.append(decode_telemetry(frame) if opcode==TELEMETRY_COMMAND
                                 else decode_precise_position(frame))
                    del self._buffer[:frame_size]
                except ValueError:
                    del self._buffer[0]
            else:
                del self._buffer[0]

    def feed(self, data: bytes) -> list[Telemetry]:
        """Backwards compatible legacy API used by the existing tests."""
        return [v for v in self.feed_messages(data) if isinstance(v,Telemetry)]


def display_float(value: float, precision: int = 3) -> str:
    return f'{value:.{precision}f}' if math.isfinite(value) else '--'
