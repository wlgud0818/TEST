"""WP route follower, independent of GUI and motors.

Local tangent-plane geometry (metres), line-of-sight path guidance and
bounded PD cross-track/yaw feedback.  *NOT* a guarantee of <=3 m error:
hydrodynamics, GPS, winds and current determine attainable accuracy.
All outputs are body-axis commands, then the existing SAC4 mixer allocates them.
"""
from __future__ import annotations
from dataclasses import dataclass
import math
import time

R_EARTH = 6371008.8


def wrap_deg(deg):
    return (deg + 180.0) % 360.0 - 180.0


def relative_ne(reference, target):
    lat0, lon0 = reference
    lat1, lon1 = target
    dn = math.radians(lat1-lat0)*R_EARTH
    de = math.radians(lon1-lon0)*R_EARTH*math.cos(math.radians((lat0+lat1)/2))
    return de, dn


def move_ne(origin, east_m, north_m):
    lat, lon=origin
    nlat=lat+math.degrees(north_m/R_EARTH)
    nlon=lon+math.degrees(east_m/(R_EARTH*max(.01,math.cos(math.radians(lat)))))
    return nlat,nlon


def bound(x, mn, mx):
    return max(mn, min(mx, x))


def cross_track_geometry(segment_start, segment_end, position):
    """Signed perpendicular CTE to the *planned WP-to-WP line* (metres).

    Construct the triangle (A=previous WP, B=active WP, P=USV).
    Its signed altitude is (AB x AP) / |AB|. Positive means P is left
    of travel A->B. Along-track coordinate is the scalar projection onto AB.
    This is an infinite-line perpendicular; a separate along-track test
    detects passing B beyond the arrival circle. No dynamic reset to P.
    """
    vx, vy = relative_ne(segment_start, segment_end)
    px, py = relative_ne(segment_start, position)
    leg_length = math.hypot(vx, vy)
    if leg_length < 0.05:
        # For duplicate WP coordinates there is no unique perpendicular.
        # A zero signed cross avoids an arbitrary left/right steering bias.
        return 0.0, 0.0, leg_length
    signed_cte = (vx * py - vy * px) / leg_length
    along = (vx * px + vy * py) / leg_length
    return signed_cte, along, leg_length


@dataclass(frozen=True)
class WPGains:
    kp: float = 1.00      # LOS recovery: 1.0 * signed cross-track distance [m]
    kd: float = 0.20      # LOS recovery: 0.20 s * filtered cross-track velocity [m/s]
    heading_kp: float = 1.25  # heading P: 1/s
    heading_kd: float = 0.32 # heading D: seconds
    waypoint_radius_m: float = 4.0
    # Hull length/beam/height and mass are design references for conservative
    # corner approach. Actual thrust and damping are not yet identified.
    vessel_length_m: float = 4.350
    vessel_beam_m: float = 1.866
    vessel_height_m: float = 1.200
    vessel_mass_kg: float = 1500.0
    # Legacy 50-deg threshold retained for settings compatibility but no longer used:
    turn_stop_threshold_deg: float = 50.0
    turn_heading_tolerance_deg: float = 5.0
    turn_stopped_sog_kn: float = 0.30
    turn_brake_settle_s: float = 0.7  # SOG low for 0.7s before align phase
    turn_settle_s: float = 3.0   # heading continuously within +/-5deg for 3s
    turn_timeout_s: float = 45.0
    # FIELD FIX v3.5.3.1: Align with PURE YAW. The companion client suppresses
    # bow yaw allocation whenever surge is nonzero; mixing GNSS station-keeping
    # surge/sway into a +/-100 deg turn inadvertently weakens/reverses torque.
    # These are command fractions, not calibrated thrust or achievable turn rate.
    align_max_yaw_fraction: float = 0.80     # 2880 at speed limit 3600 (was 1980)
    align_error_scale_deg: float = 28.0       # reach yaw limit at ~28 deg error
    align_rate_damping: float = 4.0           # scale existing heading D on yaw rate
    align_yaw_ramp_up_per_s: float = 3200.0   # bounded initial command rise
    align_yaw_ramp_down_per_s: float = 9000.0 # release quickly to avoid overshoot
    # Reduced speed within this many metres of a 90-degree turn.
    corner_lookahead_m: float = 12.0
    corner_min_speed_fraction: float = 0.50
    xte_target_m: float = 3.0  # lateral correction activates strictly beyond 3 m
    # v3.5.3.3 FIELD WP3->WP4 TUNING (24 Nov 2026): severe diagonal
    # thrust produced uncontrolled yaw. Recover by modest LOS steering, not
    # surge+sway saturation. These parameters are conservative defaults,
    # not identified hydrodynamic gains.
    # Continuous line-of-sight (LOS) guidance: correct small cross-track
    # errors BEFORE the 3m recovery alarm threshold. These are conservative
    # uncalibrated starting parameters, not guaranteed 1.5t vessel gains.
    tracking_lookahead_m: float = 12.0
    tracking_max_bias_deg: float = 25.0
    recovery_lookahead_m: float = 9.0
    recovery_max_bias_deg: float = 32.0
    recovery_release_m: float = 2.3   # hysteresis below 3 m activation
    recovery_abort_m: float = 6.0  # operator intervention; do not chase a runaway 8m deviation
    recovery_forward_cap: float = 0.62
    # Large, persistent heading loss only. Steering corrections of 20-30deg
    # must NOT be interpreted as loss of heading and re-enter align forever.
    heading_realign_deg: float = 55.0
    heading_realign_hard_deg: float = 85.0
    heading_realign_hold_s: float = 2.5
    heading_realign_cooldown_s: float = 8.0
    follow_yaw_scale_deg: float = 43.0
    follow_max_yaw_fraction: float = 0.62
    follow_turn_timeout_s: float = 15.0  # do not hold pure yaw without progress forever
    depart_ramp_s: float = 3.0
    depart_initial_fraction: float = 0.40
    speed_limit: int = 3600
    cruise_mps: float = 0.78  # ~1.52 kn normal WP objective, below 2-kn operational ceiling
    speed_soft_limit_kn: float = 1.65  # start scaling thrust before the ceiling
    speed_hard_limit_kn: float = 2.0   # SOG overspeed interlock; not guaranteed stopping distance

    def validate(self):
        if not (0 <= self.kp <= 5 and 0 <= self.kd <= 5 and
                0 <= self.heading_kp <= 8 and 0 <= self.heading_kd <= 5 and
                .5 <= self.waypoint_radius_m <= 10.0 and
                1.0 <= self.xte_target_m <= 10.0 and
                100 <= self.speed_limit <= 32767 and .2 <= self.cruise_mps <= 4 and
                1.0 <= self.vessel_length_m <= 30 and .5 <= self.vessel_beam_m <= 15 and
                .3 <= self.vessel_height_m <= 10 and 10 <= self.vessel_mass_kg <= 50000 and
                2 <= self.corner_lookahead_m <= 30 and
                1 <= self.turn_stop_threshold_deg <= 180 and
                1 <= self.turn_heading_tolerance_deg <= 20 and
                .05 <= self.turn_stopped_sog_kn <= .8 and
                .2 <= self.turn_brake_settle_s <= 5 and
                1.0 <= self.turn_settle_s <= 10 and
                5 <= self.turn_timeout_s <= 120 and
                .2 <= self.align_max_yaw_fraction <= .95 and
                5 <= self.align_error_scale_deg <= 90 and
                0.5 <= self.align_rate_damping <= 12 and
                100 <= self.align_yaw_ramp_up_per_s <= 10000 and
                500 <= self.align_yaw_ramp_down_per_s <= 30000 and
                .1 <= self.corner_min_speed_fraction <= 1.0 and
                0.8 <= self.speed_soft_limit_kn < self.speed_hard_limit_kn <= 2.0 and
                self.cruise_mps < self.speed_soft_limit_kn * 0.514444 and
                5 <= self.tracking_lookahead_m <= 50 and
                1 <= self.tracking_max_bias_deg <= 35 and
                5 <= self.recovery_lookahead_m <= 50 and
                1 <= self.recovery_max_bias_deg <= 40 and
                0 < self.recovery_release_m < self.xte_target_m and
                self.xte_target_m < self.recovery_abort_m <= 30 and
                .1 <= self.recovery_forward_cap <= .8 and
                5 <= self.heading_realign_deg <= 80 and
                self.heading_realign_deg < self.heading_realign_hard_deg <= 90 and
                .2 <= self.heading_realign_hold_s <= 5 and
                1 <= self.heading_realign_cooldown_s <= 30 and
                15 <= self.follow_yaw_scale_deg <= 70 and
                .2 <= self.follow_max_yaw_fraction <= .8 and
                5 <= self.follow_turn_timeout_s <= 60 and
                .5 <= self.depart_ramp_s <= 15 and
                .05 <= self.depart_initial_fraction <= 1):
            raise ValueError('WP 제어 설정의 허용 범위를 확인하세요.')


@dataclass(frozen=True)
class NavSample:
    latitude: float
    longitude: float
    yaw: float                  # clockwise from true north, degrees
    fix_valid: bool
    measured_at: float         # monotonic timestamp of most recent B1 packet
    speed_knots: float = 0.0   # RMC speed over ground (knots), from client B1; not propeller RPM


@dataclass(frozen=True)
class WPStep:
    surge: int = 0
    sway: int = 0
    yaw: int = 0
    xte_m: float = 0.0
    distance_m: float = 0.0
    waypoint_number: int = 0
    status: str = '대기'
    arrived_final: bool = False
    valid: bool = False


class WPController:
    """Explicit start; no autonomous control without valid GNSS and fresh INS.

    Finishing pauses for operator choice. Every leg stops/aligns before departure.
    """
    def __init__(self, gains=None):
        self.gains=gains or WPGains()
        self.gains.validate()
        self.points=[]
        self.index=0
        self.start_position=None
        self.active=False
        self.awaiting_choice=False
        self.message='WP OFF'
        self._previous=None
        self._cross_dps=0.
        self._previous_yaw=None
        self._yaw_rate=0.
        self._last_step_at=None
        self._last_fix=None
        self._phase='follow'  # follow | brake | align
        self._leg_start=None
        self._leg_heading=None
        self._turn_heading=None
        self._turn_anchor=None
        self._turn_start_at=None
        self._turn_stable_since=None
        self._hold_previous_position=None
        self._hold_previous_at=None
        self._hold_velocity_ne=(0.,0.)
        self.turn_count=0
        self.turn_alignment_timeouts=0
        self._alignment_timeout_depart_until=0.0
        self._recovery_active=False
        self._heading_outside_since=None
        self._last_align_completed_at=None
        self._current_target_heading=None
        self.heading_realign_count=0
        self._realign_used_this_leg=False
        self._overshoot_realign_used=False
        self._follow_high_error_since=None

    @property
    def current_target_heading(self):
        # True guidance heading, including a temporary LOS recovery bias.
        return self._turn_heading if self._phase in ('brake','align') else self._current_target_heading

    def set_gains(self, gains):
        gains.validate()
        self.gains=gains

    @staticmethod
    def valid_fix(sample, now):
        return bool(sample and sample.fix_valid and
                    all(math.isfinite(v) for v in (sample.latitude, sample.longitude, sample.yaw, sample.speed_knots)) and
                    -85 <= sample.latitude <= 85 and -180 <= sample.longitude <= 180 and
                    0 <= sample.speed_knots <= 30 and
                    0 <= now-sample.measured_at <= 1.0 and
                    not (sample.latitude == 0 and sample.longitude == 0))

    @property
    def phase(self):
        """Read-only guidance state for the operator display."""
        return self._phase

    @property
    def turn_heading(self):
        return self._turn_heading

    def _reset_mission_transients(self):
        """Discard *all* per-run state before route replacement or re-arm.

        Retaining brake/align, its 45-second timeout, or the soft-departure
        window from the last route can cause commands for an obsolete leg.
        """
        self._reset_differentiators()
        self._phase='follow'
        self._leg_start=None
        self._leg_heading=None
        self._turn_heading=None
        self._turn_anchor=None
        self._turn_start_at=None
        self._turn_stable_since=None
        self._align_started_at=None
        self._hold_previous_position=None
        self._hold_previous_at=None
        self._hold_velocity_ne=(0.,0.)
        self._alignment_timeout_depart_until=0.0
        self._turn_yaw_last_cmd=0.0
        self._turn_yaw_last_at=None
        self.turn_count=0
        self.turn_alignment_timeouts=0
        self._recovery_active=False
        self._heading_outside_since=None
        self._last_align_completed_at=None
        self._current_target_heading=None
        self.heading_realign_count=0
        self._realign_used_this_leg=False
        self._overshoot_realign_used=False
        self._follow_high_error_since=None

    def start(self, points, sample, *, now=None):
        now=time.monotonic() if now is None else float(now)
        if not self.valid_fix(sample,now):
            raise ValueError('WP 시작에는 최근 1초 이내 GNSS Fix 및 INS Yaw가 필요합니다.')
        if sample.speed_knots >= self.gains.speed_hard_limit_kn:
            raise ValueError('현재 SOG 2.0 kn 이상: WP 시작 불가')
        if not points:
            raise ValueError('먼저 WP 좌표를 1개 이상 등록하세요.')
        if len(points)>1000:
            raise ValueError('WP는 최대 1000점까지 운항할 수 있습니다.')
        for a,b in points:
            if not all(map(math.isfinite,(a,b))) or not (-85<=a<=85 and -180<=b<=180):
                raise ValueError('WP 좌표가 유효하지 않습니다.')
        # Replace route atomically only after validating the new set.
        self._reset_mission_transients()
        self.points=[tuple(map(float,p)) for p in points]
        self.start_position=(sample.latitude,sample.longitude)
        self.index=0
        self.active=True
        self.awaiting_choice=False
        # Every WP segment starts with a stop/heading alignment, including WP1.
        self._begin_turn(sample, now, relative_ne(self.start_position, self.points[0]),
                         brake=sample.speed_knots>self.gains.turn_stopped_sog_kn)
        self.message='WP1 최초 헤딩 정렬'

    def realign_current_waypoint(self, sample, *, now=None):
        """Neutral/re-arm the CURRENT WP after operator INS offset update.

        Re-initializes turn/heading acceptance timers and all derivative state.
        Crucially, never jumps back to WP1 and never starts forward motion
        until the normal brake/alignment guard has completed.
        """
        now = time.monotonic() if now is None else float(now)
        if not self.active or not self.points or self.index >= len(self.points):
            raise ValueError('재정렬할 활성 WP가 없습니다.')
        if not self.valid_fix(sample, now):
            raise ValueError('보정 직후 최신 GNSS·INS 데이터가 없습니다.')
        if sample.speed_knots >= self.gains.speed_hard_limit_kn:
            raise ValueError('속도 제한을 초과해 WP 재정렬 불가')
        self._reset_differentiators()
        self._last_fix = None
        self._alignment_timeout_depart_until = 0.0
        pos = (sample.latitude, sample.longitude)
        self._begin_turn(sample, now, relative_ne(pos, self.points[self.index]),
                         brake=sample.speed_knots > self.gains.turn_stopped_sog_kn)
        self.message = f'WP{self.index + 1} 헤딩 보정 변경 → 재정렬'

    def _reset_differentiators(self):
        self._previous=None
        self._previous_yaw=None
        self._cross_dps=0.
        self._yaw_rate=0.
        self._last_step_at=None
        self._last_fix=None
        # Reset measurement differentiators, never reset turn phase here.

    def stop(self, reason='운항 중지'):
        self.active=False
        self.awaiting_choice=False
        self.message=reason
        self._reset_mission_transients()

    def pause(self, reason='운항 일시 정지'):
        self.active=False
        self.message=reason
        self._reset_mission_transients()

    def decide(self, repeat, sample, *, now=None):
        now=time.monotonic() if now is None else float(now)
        if not self.awaiting_choice:
            raise ValueError('임무 완료 선택 대기 상태가 아닙니다.')
        self.awaiting_choice=False
        if repeat:
            if not self.valid_fix(sample,now):
                self.stop('GNSS/INS 미수신: 반복 불가')
                raise ValueError('위치·선수각이 확인되지 않아 반복 운항 불가')
            # The return leg runs directly from final WP to WP1, not a teleport.
            self.index=0
            self.start_position=self.points[-1]
            self.active=True
            self.message='WP1 복귀 후 반복'
            self._reset_mission_transients()
            # A return leg is always aligned first as well.
            self._begin_turn(sample,now,relative_ne((sample.latitude,sample.longitude),self.points[0]),
                             brake=sample.speed_knots>self.gains.turn_stopped_sog_kn)
        else:
            self.stop('WP 임무 종료')

    @staticmethod
    def _path_angle(incoming, outgoing):
        a=math.atan2(incoming[1],incoming[0]); b=math.atan2(outgoing[1],outgoing[0])
        return abs(wrap_deg(math.degrees(b-a)))

    def _begin_turn(self, sample, now, next_leg, *, brake=True, preserve_leg=False):
        # Capture actual arrival coordinate as position-hold point. The radius
        # check is still against the nominal waypoint, never moved silently.
        self._phase='brake' if brake else 'align'
        self._turn_anchor=(sample.latitude,sample.longitude)
        if not preserve_leg:
            self._realign_used_this_leg=False
            self._overshoot_realign_used=False
            self._follow_high_error_since=None
            # The cross-track baseline is the actual *planned* WP segment:
            # mission start -> WP1; WP(i-1) -> WP(i) thereafter. Using the
            # measured position at turn entry silently translates the line.
            self._leg_start=(self.start_position if self.index == 0
                             else self.points[self.index-1])
        self._turn_heading=(90.-math.degrees(math.atan2(next_leg[1],next_leg[0])))%360
        if not preserve_leg:
            self._leg_heading=self._turn_heading
        self._current_target_heading=self._turn_heading
        self._heading_outside_since=None
        self._turn_start_at=now
        self._turn_stable_since=None
        self._hold_previous_position=None
        self._hold_previous_at=None
        self._hold_velocity_ne=(0.,0.)
        self._align_started_at=now if not brake else None
        self._turn_yaw_last_cmd=0.0
        self._turn_yaw_last_at=None
        self.turn_count+=1

    def _turn_step(self, sample, now, distance):
        # This is a position-stabilising PD controller during brake/align;
        # GNSS-derived velocity estimate is heavily filtered to avoid 10Hz noise.
        pos=(sample.latitude,sample.longitude)
        # Actual signed cross-track offset from newly active segment during
        # stop/turn. Do not misleadingly report 0.0m in the operator UI.
        origin=(self.start_position if self.index == 0 else self.points[self.index-1])
        cross, _, _ = cross_track_geometry(origin, self.points[self.index], pos)
        if self._hold_previous_position is not None:
            dt=now-self._hold_previous_at
            if .05<=dt<=.5:
                dx=relative_ne(self._hold_previous_position,pos)
                v_ne=(bound(dx[0]/dt,-1.8,1.8),bound(dx[1]/dt,-1.8,1.8))
                ov=self._hold_velocity_ne
                self._hold_velocity_ne=(.85*ov[0]+.15*v_ne[0],.85*ov[1]+.15*v_ne[1])
        self._hold_previous_position=pos
        self._hold_previous_at=now
        error_e,error_n=relative_ne(pos,self._turn_anchor)
        # v3.5.3.6: in v3.5.3.5 the 6m CTE check existed only in FOLLOW.
        # ALIGN could therefore drift 13m off the planned leg while never
        # crossing 6m from its *changing* turn anchor. Apply a single corridor
        # interlock to all phases without ever moving the planned baseline.
        if abs(cross) >= self.gains.recovery_abort_m:
            self.pause('CTE 6m 이상 이탈(정렬 중): WP 중지 · 운용자 확인')
            return WPStep(xte_m=cross,distance_m=distance,waypoint_number=self.index+1,status=self.message)
        if math.hypot(error_e,error_n)>6.0:
            self.pause('WP 회전 중 6m 이상 위치 이탈: 안전 정지')
            return WPStep(xte_m=cross,distance_m=distance,waypoint_number=self.index+1,status=self.message)
        # A timeout caused by inability to brake is a safety stop. A timeout
        # *after* braking, while aligning, proceeds to the already-selected
        # next waypoint on the following 10Hz tick, unless other safety checks
        # (fresh GNSS/INS, speed ceiling, large position drift) are violated.
        if self._phase=='brake' and now-self._turn_start_at>=self.gains.turn_timeout_s:
            self.pause('WP 정지 실패: 수동 확인 필요')
            return WPStep(xte_m=cross,distance_m=distance,waypoint_number=self.index+1,status=self.message)
        if (self._phase=='align' and self._align_started_at is not None and
                now-self._align_started_at>=self.gains.turn_timeout_s):
            self._phase='follow'
            self._turn_heading=None
            self._turn_stable_since=None
            self.turn_alignment_timeouts+=1
            # Gentle departure on wrong heading, rather than full WP surge.
            self._alignment_timeout_depart_until=now+3.0
            self._reset_differentiators()
            self.message='WP 헤딩 정렬 시간 초과 → 다음 WP 자동 출발'
            return WPStep(xte_m=cross,distance_m=distance,waypoint_number=self.index+1,
                          status=self.message,valid=True)
        vel_e,vel_n=self._hold_velocity_ne
        # No integral windup. Hold point error maximum -> conservative bounded thrust.
        requested_e=bound(.6*error_e-.65*vel_e,-.55,.55)
        requested_n=bound(.6*error_n-.65*vel_n,-.55,.55)
        if self._previous_yaw is not None and self._last_step_at is not None:
            yd=now-self._last_step_at
            if .025<=yd<=.6:
                r=wrap_deg(sample.yaw-self._previous_yaw)/yd
                self._yaw_rate=.7*self._yaw_rate+.3*bound(r,-120,120)
        self._previous_yaw=sample.yaw
        self._last_step_at=now
        h=math.radians(sample.yaw)
        forward=(math.sin(h),math.cos(h))
        right=(math.cos(h),-math.sin(h))
        u=forward[0]*requested_e+forward[1]*requested_n
        v=right[0]*requested_e+right[1]*requested_n
        cap=self.gains.speed_limit
        yaw_error=wrap_deg(self._turn_heading-sample.yaw)
        # IMPORTANT - hardware.mix() at the client gives heading very little
        # authority when surge != 0; if surge flips sign, so can the effective
        # turning moment. During ALIGN we prioritize a pure-yaw command:
        # *surge = sway = 0*. Do not fight the turn with GNSS position hold.
        # Brake phase is still position-stabilized; a >6m drift remains a stop.
        yaw_pd=(self.gains.heading_kp*yaw_error-
                self.gains.heading_kd*self.gains.align_rate_damping*self._yaw_rate)
        raw_yaw=cap*bound(yaw_pd/self.gains.align_error_scale_deg,
                          -self.gains.align_max_yaw_fraction,
                           self.gains.align_max_yaw_fraction)
        if abs(yaw_error)<0.6 and abs(self._yaw_rate)<0.5:
            raw_yaw=0.0
        # Slew limit rising demand, but remove power more quickly as the
        # target is reached. This avoids a full-output step on a 1.5t hull.
        cmd_dt=(.1 if self._turn_yaw_last_at is None else
                bound(now-self._turn_yaw_last_at,.025,.30))
        prev=self._turn_yaw_last_cmd
        rising=abs(raw_yaw)>abs(prev) and raw_yaw*prev>=0
        rate=(self.gains.align_yaw_ramp_up_per_s if rising
              else self.gains.align_yaw_ramp_down_per_s)
        yaw_command=int(round(bound(raw_yaw,prev-rate*cmd_dt,prev+rate*cmd_dt)))
        self._turn_yaw_last_cmd=float(yaw_command)
        self._turn_yaw_last_at=now
        if self._phase=='brake':
            status='WP 정지 중'
            self._turn_stable_since=(now if sample.speed_knots<=self.gains.turn_stopped_sog_kn and
                                     self._turn_stable_since is None else self._turn_stable_since)
            if sample.speed_knots>self.gains.turn_stopped_sog_kn:
                self._turn_stable_since=None
            if self._turn_stable_since is not None and now-self._turn_stable_since>=self.gains.turn_brake_settle_s:
                self._phase='align'
                self._align_started_at=now
                self._turn_stable_since=None
            # Prioritise stopping near the waypoint; reverse only when forward
            # speed remains high and heading is aligned with incoming leg.
            return WPStep(round(cap*bound(u/self.gains.cruise_mps,-.65,.65)),
                          round(cap*bound(v/self.gains.cruise_mps,-.65,.65)),0,
                          cross,distance,self.index+1,status,False,True)
        status='WP 헤딩 정렬'
        # During ALIGN the operator-requested acceptance criterion is yaw only:
        # +/-5 deg continuously for 3s. GPS SOG includes water-current drift,
        # so treating SOG>0.3kn as heading misalignment can hold the turn until
        # a 45s timeout even with the INS angle already aligned.
        if abs(yaw_error)<=self.gains.turn_heading_tolerance_deg:
            if self._turn_stable_since is None:self._turn_stable_since=now
            if now-self._turn_stable_since>=self.gains.turn_settle_s:
                self._phase='follow'
                self._turn_heading=None
                self._turn_stable_since=None
                self._reset_differentiators()
                self._last_align_completed_at=now
                return WPStep(0,0,0,cross,distance,self.index+1,'WP 헤딩 정렬 완료',False,True)
        else:
            self._turn_stable_since=None
        # Never reintroduce surge/sway here: mixed commands can invert yaw
        # even with a positive heading error (observed in 2026-11-24 logs).
        return WPStep(0,0,yaw_command,
                      cross,distance,self.index+1,status,False,True)

    def step(self, sample, *, now=None):
        now=time.monotonic() if now is None else float(now)
        if not self.active:
            return WPStep(status=self.message)
        if not self.valid_fix(sample,now):
            self.pause('위치/INS 유효성 상실: WP 정지')
            return WPStep(status=self.message)
        pos=(sample.latitude,sample.longitude)
        # Position jump or impossible GNSS translation -> stop rather than follow glitch.
        if self._last_fix is not None:
            old_pos, old_at=self._last_fix
            dt=now-old_at
            if dt>0 and math.hypot(*relative_ne(old_pos,pos)) > max(8.0,dt*8.0):
                self.pause('GNSS 위치 급변: WP 정지')
                return WPStep(status=self.message)
        self._last_fix=(pos,now)
        # GPS SOG is needed to bound the WP mission's operating-speed command.
        # If SOG is already at/above 2 kn, latch a neutral stop instead of
        # attempting to continue guidance under an uncontrolled overspeed.
        if sample.speed_knots >= self.gains.speed_hard_limit_kn:
            self.pause('WP 속도 제한 초과(2.0 kn): 수동 확인 필요')
            return WPStep(status=self.message)
        waypoint_no=self.index+1
        target=self.points[self.index]
        to_target=relative_ne(pos,target)
        distance=math.hypot(*to_target)
        if self._phase in ('brake','align'):
            return self._turn_step(sample,now,distance)
        if distance <= self.gains.waypoint_radius_m:
            completed_leg_origin=(self.start_position if self.index == 0
                                  else self.points[self.index-1])
            self.index+=1
            self._reset_differentiators()
            if self.index>=len(self.points):
                self.active=False
                self.awaiting_choice=True
                self.message='모든 WP 도달 · 반복/종료 선택 대기'
                final_cross, _, _=cross_track_geometry(completed_leg_origin,target,pos)
                return WPStep(xte_m=final_cross, distance_m=distance,
                              waypoint_number=len(self.points),
                              status=self.message, arrived_final=True,valid=True)
            waypoint_no=self.index+1
            target=self.points[self.index]
            self._begin_turn(sample,now,relative_ne(pos,target),
                             brake=sample.speed_knots>self.gains.turn_stopped_sog_kn)
            return self._turn_step(sample,now,math.hypot(*relative_ne(pos,target)))
        # Consistent with the map: origin = planned previous WP, NEVER
        # the (offset) GNSS position where the previous WP was accepted.
        origin=(self.start_position if self.index == 0 else self.points[self.index-1])
        leg=relative_ne(origin,target)
        cross, along, leg_len = cross_track_geometry(origin,target,pos)
        if leg_len < .05:
            leg=to_target
            leg_len=max(.01,distance)
        tx,ty=leg[0]/leg_len,leg[1]/leg_len
        nx,ny=-ty,tx  # left normal (East, North)
        dt=0 if self._last_step_at is None else now-self._last_step_at
        if self._previous is not None and .025<=dt<=.6:
            dx=relative_ne(self._previous,pos)
            dx_cross=(dx[0]*nx+dx[1]*ny)/dt
            # low-pass estimated CTE velocity for noisy GNSS
            self._cross_dps=.65*self._cross_dps+.35*bound(dx_cross,-5,5)
            yaw_rate=wrap_deg(sample.yaw-self._previous_yaw)/dt
            self._yaw_rate=.65*self._yaw_rate+.35*bound(yaw_rate,-120,120)
        else:
            self._cross_dps=0.
            self._yaw_rate=0.
        self._previous=pos
        self._previous_yaw=sample.yaw
        self._last_step_at=now
        # Apply the planned-line safety corridor BEFORE any missed-WP or
        # realignment branch. In the previous release, an overshoot could
        # enter ALIGN repeatedly and bypass the 6m CTE safety check.
        if abs(cross) >= self.gains.recovery_abort_m:
            self.pause('CTE 6m 이상 이탈: WP 중지 · 운용자 확인')
            return WPStep(0,0,0,cross,distance,waypoint_no,self.message,False,False)

        # An overshot WP outside its arrival circle should not cause
        # ALIGN -> FOLLOW -> ALIGN forever. Permit one stop/realignment
        # toward that WP; after it, track the point continuously with reduced
        # surge, unless unable to steer (then pause for operator review).
        overshot=along>leg_len and distance>self.gains.waypoint_radius_m
        if overshot and not self._overshoot_realign_used:
            self._overshoot_realign_used=True
            self._begin_turn(sample,now,to_target,
                             brake=sample.speed_knots>self.gains.turn_stopped_sog_kn,
                             preserve_leg=True)
            self.message='WP 목표 통과(반경 밖) → 1회 재정렬'
            return WPStep(0,0,0,cross,distance,waypoint_no,self.message,False,True)
        self._recovery_active = (abs(cross) > self.gains.xte_target_m if not self._recovery_active
                                 else abs(cross) > self.gains.recovery_release_m)
        nominal_heading=(self._leg_heading if self._leg_heading is not None else
                         (90-math.degrees(math.atan2(ty,tx)))%360)
        # Continuous cross-track guidance, *including the range below 3m*.
        # Positive signed cross is left of AB; clockwise compass heading must
        # increase to steer back right. D damps movement away from the leg.
        error_lateral=(self.gains.kp*cross+self.gains.kd*self._cross_dps)
        lookahead=(self.gains.recovery_lookahead_m if self._recovery_active else
                   self.gains.tracking_lookahead_m)
        max_bias=(self.gains.recovery_max_bias_deg if self._recovery_active else
                  self.gains.tracking_max_bias_deg)
        bias=bound(math.degrees(math.atan2(error_lateral,lookahead)),
                   -max_bias,max_bias)
        if overshot:
            # The geometrically closest line point lies behind the vessel;
            # use target bearing for the remainder of the one allowed rescue
            # attempt rather than rearming the turn state every 100ms.
            target_heading=(90-math.degrees(math.atan2(to_target[1],to_target[0])))%360
            self._recovery_active=True
        else:
            target_heading=(nominal_heading+bias)%360
        self._current_target_heading=target_heading
        heading_err=wrap_deg(target_heading-sample.yaw)
        if abs(heading_err)>=45.0:
            if self._follow_high_error_since is None:
                self._follow_high_error_since=now
            elif now-self._follow_high_error_since>=self.gains.follow_turn_timeout_s:
                self.pause('WP 주행 중 방향 회복 실패: 자동운항 중지 · 운용자 확인')
                return WPStep(0,0,0,cross,distance,waypoint_no,self.message,False,False)
        else:
            self._follow_high_error_since=None

        # Only an extraordinary heading upset may trigger a new stop/align.
        # A 20-30deg LOS guidance adjustment is *intentional* steering, not
        # evidence that the original heading alignment failed. Limit to one
        # automatic re-align per leg; never start an endless retry cycle.
        deviation=abs(wrap_deg(nominal_heading-sample.yaw))
        # A true near-90deg attitude disagreement is not a gentle curve and
        # must never carry positive surge merely because of a post-align
        # cooldown. This is a safety stop, not another endless ALIGN cycle.
        if deviation >= self.gains.heading_realign_hard_deg and (not overshot):
            self.pause('WP 선수각 심각한 이탈: 추진 중립 · 운용자 확인')
            return WPStep(0,0,0,cross,distance,waypoint_no,self.message,False,False)
        cooldown=(self._last_align_completed_at is not None and
                  now-self._last_align_completed_at < self.gains.heading_realign_cooldown_s)
        if not cooldown and not overshot:
            if deviation >= self.gains.heading_realign_hard_deg:
                trip=True
            elif deviation>=self.gains.heading_realign_deg:
                if self._heading_outside_since is None:
                    self._heading_outside_since=now
                trip=now-self._heading_outside_since>=self.gains.heading_realign_hold_s
            else:
                self._heading_outside_since=None
                trip=False
        else:
            self._heading_outside_since=None
            trip=False
        if trip:
            if self._realign_used_this_leg:
                self.pause('WP 선수각 지속 이탈: 재정렬 반복 방지 · 운용자 확인')
                return WPStep(0,0,0,cross,distance,waypoint_no,self.message,False,False)
            desired=math.radians(target_heading)
            self._realign_used_this_leg=True
            self._begin_turn(sample,now,(math.sin(desired),math.cos(desired)),
                             brake=sample.speed_knots>self.gains.turn_stopped_sog_kn,
                             preserve_leg=True)
            self.heading_realign_count+=1
            self._reset_differentiators()
            self.message='WP 선수각 큰 이탈: 1회 재정렬'
            return WPStep(0,0,0,cross,distance,waypoint_no,self.message,False,True)

        # More authority for continuous curving, while the ACTUAL v3.4.3
        # client mixer still limits bow-only yaw to the concurrent surge word.
        yaw_rate_ref=self.gains.heading_kp*heading_err
        yaw_f=bound((yaw_rate_ref-self.gains.heading_kd*self._yaw_rate)/
                    self.gains.follow_yaw_scale_deg,
                    -self.gains.follow_max_yaw_fraction,
                     self.gains.follow_max_yaw_fraction)
        # 1.5 tonne hull: approach EVERY WP with reduced surge, because every
        # waypoint now requires stop+heading alignment. Position hold still
        # governs the final stop, not this open-loop reduction alone.
        forward_fraction=bound(distance/(self.gains.waypoint_radius_m+3.0),.35,1.0)
        approach=bound((self.gains.corner_lookahead_m-distance)/
                       self.gains.corner_lookahead_m,0.0,1.0)
        forward_fraction *= 1.0-(1.0-self.gains.corner_min_speed_fraction)*approach
        forward_fraction*=bound(math.cos(math.radians(heading_err)),.75,1.0)
        # CTE corrections are only enabled beyond 3m. In that case reduce
        # de-prioritise along-track speed while retaining sway/yaw authority.
        if self._recovery_active:
            forward_fraction=min(forward_fraction,self.gains.recovery_forward_cap)
        if overshot:
            forward_fraction=min(forward_fraction,.30)
        # Preserve physical steering authority: in Navigation v3.4.3 the
        # bow-only yaw correction is bounded by |surge|, not the original
        # requested yaw number. The output below therefore never assumes an
        # independent yaw motor channel during forward travel.
        if abs(heading_err)>=8.0:
            forward_fraction=min(forward_fraction,0.55)
        if abs(heading_err)>=25.0:
            forward_fraction=min(forward_fraction,0.30)
        if abs(heading_err)>=45.0:
            # Still in FOLLOW state: rotate with the existing pure-yaw mixer
            # rather than repeatedly rearming the 3-second ALIGN timer.
            # Important because Navigation v3.4.3 cannot supply independent
            # yaw torque while positive SURGE is saturating its bow motor.
            forward_fraction=0.0
        # GNSS RMC SOG speed governor, independent of guessed motor force.
        # Reduce SURGE early enough to let a ~1,500-kg boat coast, without
        # disabling heading and lateral recovery control. These are throttle
        # constraints; no numerical bound can guarantee the physical boat's
        # speed under strong ambient currents or an uncalibrated motor.
        sog_mps=sample.speed_knots * 0.514444
        soft_mps=self.gains.speed_soft_limit_kn * 0.514444
        hard_mps=self.gains.speed_hard_limit_kn * 0.514444
        speed_pd=bound(.72 + 1.25*(self.gains.cruise_mps-sog_mps),0.0,1.0)
        if sog_mps > soft_mps:
            # Smoothly taper forward thrust to zero before 2 knots.
            speed_pd=min(speed_pd,bound((hard_mps-sog_mps)/(hard_mps-soft_mps),0.,1.))
        forward_fraction=min(forward_fraction,speed_pd)
        # Alignment timeout never releases full propulsion immediately.
        if now < self._alignment_timeout_depart_until:
            forward_fraction=min(forward_fraction,0.30)
        # Surge rises gently after a heading alignment, preventing the
        # immediate high-thrust lateral drift seen at WP4 in the field.
        if self._last_align_completed_at is not None:
            age=max(0.0,now-self._last_align_completed_at)
            ramp=bound(age/self.gains.depart_ramp_s,0.0,1.0)
            forward_fraction=min(forward_fraction,
                self.gains.depart_initial_fraction+(1-self.gains.depart_initial_fraction)*ramp)
        cap=self.gains.speed_limit
        surge=round(cap*forward_fraction)
        # The client uses bow-only motor reduction for Yaw while Surge>0.
        # Do not request so much yaw that one bow motor reaches zero:
        # maintain an 8% positive propulsion margin (pure yaw when Surge=0
        # is intentionally exempt and still uses the four-motor turn mixer).
        if surge>0:
            yaw_f=bound(yaw_f,-0.92*surge/cap,0.92*surge/cap)
        # ZERO sway during WP follow/recovery: preserve matched port/stbd
        # thrust and yaw priority. A heading-based LOS correction replaces
        # unverified diagonal allocation until field torque mapping is known.
        sway=0
        yaw=round(cap*yaw_f)
        status=('경로 복귀' if self._recovery_active else '경로 추종')
        return WPStep(surge,sway,yaw,cross,distance,waypoint_no,status,False,True)
