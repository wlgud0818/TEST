"""Deterministic multi-key manual mixer, independent of GUI/network.

The C# program used six separate timers; whichever timer wrote last won.
This controller keeps a SET of pressed keys and calculates ONE merged packet
per timer tick. At most TWO keys may be held simultaneously.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import time

from protocol import manual_packet, stop_packet

CONTROL_KEYS = frozenset('WSADQE')


def _approach(value: int, target: int, step: int) -> int:
    return min(target, value + step) if value < target else max(target, value - step)


def _sign(positive: bool, negative: bool) -> int:
    return int(positive) - int(negative)


@dataclass
class Settings:
    speed_limit: int = 3600
    speed_gain: int = 100
    combined_yaw_ratio: float = 0.50  # correction ratio for 2-key turns AND diagonals
    interval_ms: int = 100
    hold_kp_ratio_per_degree: float = 0.04   # 4% / degree: stronger straight/diagonal heading hold
    hold_kd_ratio_per_dps: float = 0.0050    # 0.5% / (degree/s): derivative damping
    hold_max_ratio: float = 0.35            # bound correction to 35% of speed limit

    def validate(self) -> None:
        if not 1 <= self.speed_limit <= 100_000:
            raise ValueError('Speed Limit은 1~100000 사이여야 합니다.')
        if not 1 <= self.speed_gain <= self.speed_limit:
            raise ValueError('Speed Gain은 1 이상, Speed Limit 이하여야 합니다.')
        if not 0.01 <= self.combined_yaw_ratio <= 1.0:
            raise ValueError('복합 회전 비율은 1~100% 사이여야 합니다.')
        if not 20 <= self.interval_ms <= 1000:
            raise ValueError('주기는 20~1000ms 사이여야 합니다.')
        if not 0.0 <= self.hold_kp_ratio_per_degree <= 0.10:
            raise ValueError('헤딩 P 보정은 0~10%/° 이내로 입력하세요.')
        if not 0.0 <= self.hold_kd_ratio_per_dps <= 0.05:
            raise ValueError('헤딩 D 보정은 0~5%/(°/s) 이내로 입력하세요.')
        if not 0.01 <= self.hold_max_ratio <= 0.50:
            raise ValueError('헤딩 최대 보정은 1~50% 사이여야 합니다.')


class ManualController:
    def __init__(self, settings: Settings | None = None) -> None:
        self.settings = settings or Settings()
        self.settings.validate()
        self.pressed: set[str] = set()
        self.enabled = False
        self.stopped = True
        self.relay = False
        self.esc = False
        self.surge = 0
        self.sway = 0
        self.heading = 0
        # 'level' ramps acceleration while projection keeps key ratios stable.
        self._level = 0
        # Navigation_V2 legacy receiver still consumes float32 offset 16..19.
        # Updating it from measured yaw stops false 0-degree course correction.
        self.measured_yaw = 0.0
        # INS-heading stabilization is independent from the legacy target yaw.
        # It is a transient reference captured on the first straight/diagonal tick.
        self.heading_hold_enabled = True
        self.hold_reference: float | None = None
        self.hold_status = 'INS 수신 대기'
        self._yaw_received_at: float | None = None
        self._yaw_rate_dps = 0.0
        self._yaw_last = None
        self._yaw_last_at = None
        self._hold_surge_dir = 0

    @staticmethod
    def angle_error(target_deg: float, current_deg: float) -> float:
        """Shortest signed heading error for -180..180 / 0..360° domains."""
        return (target_deg - current_deg + 180.0) % 360.0 - 180.0

    def set_heading_hold_enabled(self, enabled: bool) -> None:
        self.heading_hold_enabled = bool(enabled)
        self._reset_hold()

    def _reset_hold(self) -> None:
        self.hold_reference = None
        self._hold_surge_dir = 0
        self.hold_status = 'OFF' if not self.heading_hold_enabled else '대기'

    def invalidate_yaw(self) -> None:
        self._yaw_received_at = None
        self._yaw_last = None
        self._yaw_last_at = None
        self._yaw_rate_dps = 0.0
        self._reset_hold()

    def set_enabled(self, enabled: bool) -> None:
        self.enabled = bool(enabled)
        self._reset_hold()
        if not self.enabled:
            self.clear_keys()
            self._zero()
            self.stopped = True
        else:
            self.stopped = False
            self.clear_keys()
            self._zero()

    def emergency_stop(self) -> None:
        self.set_enabled(False)

    def clear_keys(self) -> None:
        self.pressed.clear()

    def set_measured_yaw(self, yaw: float, *, now: float | None = None) -> None:
        now = time.monotonic() if now is None else float(now)
        if not math.isfinite(yaw):
            self.invalidate_yaw()
            return
        current = float(yaw)
        if self._yaw_last is not None and self._yaw_last_at is not None:
            dt = now - self._yaw_last_at
            # Avoid enormous derivative spikes after long gaps / network hiccups.
            if 0.025 <= dt <= 1.0:
                measured_rate = self.angle_error(current, self._yaw_last) / dt
                if abs(measured_rate) <= 120.0:
                    self._yaw_rate_dps = 0.7 * self._yaw_rate_dps + 0.3 * measured_rate
                else:
                    self._yaw_rate_dps = 0.0
            elif dt > 1.0:
                self._yaw_rate_dps = 0.0
        self.measured_yaw = current
        self._yaw_last = current
        self._yaw_last_at = now
        self._yaw_received_at = now

    def _straight_heading_correction(self, surge_dir: int, *, now: float) -> int:
        if not self.heading_hold_enabled:
            self._reset_hold()
            return 0
        if self._yaw_received_at is None or now - self._yaw_received_at > 0.6:
            self._reset_hold()
            self.hold_status = 'INS 유효 데이터 없음'
            return 0
        if self.hold_reference is None or self._hold_surge_dir != surge_dir:
            self.hold_reference = self.measured_yaw
            self._hold_surge_dir = surge_dir
            self._yaw_rate_dps = 0.0
            self.hold_status = f'유지 {self.hold_reference:.1f}°'
            return 0
        error = self.angle_error(self.hold_reference, self.measured_yaw)
        if abs(error) > 45.0:
            # Abrupt INS heading jump / sensor error: do not command a sudden turn.
            self._reset_hold()
            self.hold_status = 'Yaw 급변: 보정 재설정'
            return 0
        # Limit the correction relative to CURRENT propulsion, not nominal
        # full-scale limit: low-speed manual movement must not receive a
        # disproportionate yaw kick after heading-error changes.
        drive = max(0, abs(self.surge))
        bound = round(drive * self.settings.hold_max_ratio)
        correction = round(drive * (
            self.settings.hold_kp_ratio_per_degree * error
            - self.settings.hold_kd_ratio_per_dps * self._yaw_rate_dps))
        correction = max(-bound, min(bound, correction))
        if abs(error) < 0.2 and abs(self._yaw_rate_dps) < 0.3:
            correction = 0
        self.hold_status = f'유지 {self.hold_reference:.1f}° / 오차 {error:+.1f}°'
        # In astern, the original single-bow attenuation inverts the yaw effect.
        return correction

    def key_down(self, key: str) -> None:
        key = key.upper()
        if self.enabled and key in CONTROL_KEYS:
            # Ignore a third NEW key. Keeping the first two avoids unexpected
            # movement changes if an operator accidentally touches another key.
            # A release always works, including when the key was not accepted.
            if key in self.pressed or len(self.pressed) < 2:
                self.pressed.add(key)

    def key_up(self, key: str) -> None:
        self.pressed.discard(key.upper())

    def _zero(self) -> None:
        self.surge = self.sway = self.heading = self._level = 0
        self._reset_hold()

    def step(self, *, now: float | None = None) -> tuple[int, int, int]:
        """One control tick; axes retain FULL primary throttle at all times.

        Previous v3 code divided ``level`` by the sum of active-axis weights,
        so W+Q unintentionally commanded all four motors at only 80% (Surge
        1600/2000). Navigation Manual v2 already attenuates one BOW thruster
        for forward+turn. We therefore hold longitudinal (or lateral, if no
        longitudinal key is down) at full ``level`` and apply an additional
        correction of ``level * combined_yaw_ratio`` to the secondary axis.

        Forward + diagonal: only the opposite-side pair loses thrust due to
        client motor saturation; forward-only pair stays at 100% command.
        Actual speed is NOT controlled by a closed-loop speed regulator.
        """
        now = time.monotonic() if now is None else float(now)
        if not self.enabled or self.stopped:
            self._zero()
            return 0, 0, 0
        surge_dir = _sign('W' in self.pressed, 'S' in self.pressed)
        sway_dir = _sign('D' in self.pressed, 'A' in self.pressed)
        heading_dir = _sign('E' in self.pressed, 'Q' in self.pressed)
        if not (surge_dir or sway_dir or heading_dir):
            self._zero()  # Zero on release / contradictory pair; no residual movement.
            return 0, 0, 0

        self._level = min(self.settings.speed_limit,
                          self._level + self.settings.speed_gain)
        # With max two active keys, at most two distinct axes are non-zero.
        # Maintain original independent full-scale single-key commands.
        correction = round(self._level * self.settings.combined_yaw_ratio)
        self.surge = surge_dir * self._level
        self.sway = sway_dir * (correction if surge_dir else self._level)
        self.heading = heading_dir * (correction if (surge_dir or sway_dir)
                                      else self._level)
        # Do not stack an automatic heading hold on top of an intentional Q/E
        # operator turn. Reacquire the new heading after the turn key is released.
        if heading_dir:
            self._reset_hold()
        elif surge_dir:
            self.heading = self._straight_heading_correction(surge_dir, now=now)
        else:
            self._reset_hold()
        # Navigation Manual v2 reduces one selected bow thruster. In astern,
        # flip wire yaw to retain the same operator-requested Q/E turn sense.
        if surge_dir < 0 and self.heading:
            self.heading = -self.heading
        return self.surge, self.sway, self.heading

    def packet(self) -> bytes:
        if not self.enabled or self.stopped:
            return stop_packet()
        axes = (self.surge, self.sway, self.heading)
        if not any(axes):
            # Matches the original C# key_control_timer_Tick neutral frame:
            # limit/gain are ZERO while Relay/ESC bytes remain controllable.
            signed_limit = signed_gain = 0
        else:
            # C# had one signed limit/gain PAIR per entire command. Negative
            # single-axis controls (S/A/Q) sent negative values. With mixed
            # signs (e.g. W+Q), no single sign can describe both directions;
            # use the strongest active axis, while all three axes retain their
            # own signed command values. Confirm receiver firmware semantics.
            dominant = max(axes, key=lambda x: abs(x))
            sign = 1 if dominant >= 0 else -1
            signed_limit = sign * self.settings.speed_limit
            signed_gain = sign * self.settings.speed_gain
        # Original C# sender captures current yaw at the start of W/S.
        # A live value is used instead of holding a target heading: this avoids
        # fighting pilot yaw commands on the unpatched legacy receiver.
        # Patched Navigation_V2 ignores this field in Manual mode.
        yaw_wire = self.measured_yaw if self.surge else 0.0
        return manual_packet(self.surge, self.sway, self.heading,
                             signed_limit, signed_gain, self.relay, self.esc,
                             reference_yaw=yaw_wire)
