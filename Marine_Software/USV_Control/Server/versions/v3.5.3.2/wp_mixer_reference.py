"""Frozen test reference of Navigation Manual v3.4.0 hardware.mix.
Used ONLY by wp_simulation.py; production always uses client/hardware.py.
"""
NEUTRAL=0x7FFF
DIAGONAL_PAIR_INVERTED=False
def clamp(x, low, high):
    return min(max(x, low), high)


def mix(surge: int, sway: int, heading: int, limit: int) -> tuple[int, int, int, int]:
    """Allocate W/S+A/D to *diagonal* rather than same-side thruster pairs.

    Physical map from original C# comment:
        T1 = bow port, T2 = stern starboard, T3 = stern port, T4 = bow starboard.
    The diagonal pairs (T1,T2) and (T3,T4) are balanced fore/aft and port/stbd.
    This preserves the previously validated W+Q / W+E single-bow yaw behavior.

    Assumes symmetric 45-degree thruster azimuth and matched drive polarities.
    A real vessel must verify left/right sign and zero-yaw under load. An
    open-loop allocation alone cannot guarantee zero yaw in current/wind.
    """
    cap = min(32767, abs(int(limit)))
    s = clamp(int(surge), -cap, cap)
    w = clamp(int(sway), -cap, cap)
    h = clamp(int(heading), -cap, cap)
    if s != 0:
        delta = [s, s, s, s]
        if w:
            reduction = min(abs(s), abs(w))
            # Moving astern reverses the effective lateral direction of a
            # particular physical thruster group, hence swap diagonal group.
            pair = (0, 1) if ((s > 0) == (w < 0)) else (2, 3)
            if DIAGONAL_PAIR_INVERTED:
                pair = (2, 3) if pair == (0, 1) else (0, 1)
            for index in pair:
                delta[index] -= (1 if s > 0 else -1) * reduction
        if h:
            # Preserve single bow-only turn correction for Q/E and INS hold.
            index = 0 if h < 0 else 3
            delta[index] -= (1 if s > 0 else -1) * min(abs(s), abs(h))
    else:
        # Keep validated pure-sway and pure-yaw behavior unchanged.
        delta = [-w + h, w + h, -w - h, w - h]
    return tuple(clamp(NEUTRAL + value, NEUTRAL - cap, NEUTRAL + cap) for value in delta)

