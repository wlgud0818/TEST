"""Hardware-free reference implementation of the Navigation_V2 Manual patch.

IMPORTANT: These values are **expected command words**, not measured RPM.
The C# server writes T1..T4 with JSerial using register addresses 5..8.
"""
from __future__ import annotations

import struct
from protocol import COMMAND_SIZE, HEADER, TRAILER

NEUTRAL = 0x7FFF


def clamp(value: int, lower: int, upper: int) -> int:
    return max(lower, min(upper, value))


def thrust_words(surge: int, sway: int, heading: int, speed_limit: int) -> tuple[int, int, int, int]:
    limit = min(32767, abs(speed_limit))
    surge = clamp(surge, -limit, limit)
    sway = clamp(sway, -limit, limit)
    heading = clamp(heading, -limit, limit)
    return tuple(clamp(NEUTRAL + delta, NEUTRAL - limit, NEUTRAL + limit)
                 for delta in (surge - sway + heading,
                               surge + sway + heading,
                               surge - sway - heading,
                               surge + sway - heading))


def from_manual_packet(packet: bytes) -> tuple[int, int, int, int]:
    if len(packet) != COMMAND_SIZE or packet[:4] != HEADER + b'\x01' or packet[-5:] != TRAILER:
        raise ValueError('not a valid manual packet')
    surge, sway, heading = struct.unpack_from('>iii', packet, 4)
    limit = struct.unpack_from('>i', packet, 23)[0]
    return thrust_words(surge, sway, heading, limit)
