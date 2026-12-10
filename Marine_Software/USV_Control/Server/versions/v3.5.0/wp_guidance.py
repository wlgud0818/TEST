"""WP route follower, independent of GUI and motors.

Local tangent-plane geometry (metres), line-of-sight path guidance and
bounded PD cross-track/yaw feedback.  *NOT* a guarantee of <=1 m error:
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


@dataclass(frozen=True)
class WPGains:
    kp: float = 0.85      # cross-track P: 1/s
    kd: float = 0.35      # cross-track D: dimensionless, using position speed
    heading_kp: float = 1.2  # heading P: 1/s
    heading_kd: float = 0.25 # heading D: seconds
    waypoint_radius_m: float = 1.0
    speed_limit: int = 2000
    cruise_mps: float = 1.0 # modelling/design speed; not a measured speed regulation

    def validate(self):
        if not (0 <= self.kp <= 5 and 0 <= self.kd <= 5 and
                0 <= self.heading_kp <= 8 and 0 <= self.heading_kd <= 5 and
                .3 <= self.waypoint_radius_m <= 1.0 and
                100 <= self.speed_limit <= 32767 and .2 <= self.cruise_mps <= 4):
            raise ValueError('WP 제어 설정의 허용 범위를 확인하세요.')


@dataclass(frozen=True)
class NavSample:
    latitude: float
    longitude: float
    yaw: float                  # clockwise from true north, degrees
    fix_valid: bool
    measured_at: float         # monotonic timestamp of most recent B1 packet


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

    Finishing pauses for operator choice. No per-WP stop-turn-forward phases.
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

    def set_gains(self, gains):
        gains.validate()
        self.gains=gains

    @staticmethod
    def valid_fix(sample, now):
        return bool(sample and sample.fix_valid and
                    all(math.isfinite(v) for v in (sample.latitude, sample.longitude, sample.yaw)) and
                    -85 <= sample.latitude <= 85 and -180 <= sample.longitude <= 180 and
                    0 <= now-sample.measured_at <= 1.0 and
                    not (sample.latitude == 0 and sample.longitude == 0))

    def start(self, points, sample, *, now=None):
        now=time.monotonic() if now is None else float(now)
        if not self.valid_fix(sample,now):
            raise ValueError('WP 시작에는 최근 1초 이내 GNSS Fix 및 INS Yaw가 필요합니다.')
        if not points:
            raise ValueError('먼저 WP 좌표를 1개 이상 등록하세요.')
        if len(points)>1000:
            raise ValueError('WP는 최대 1000점까지 운항할 수 있습니다.')
        for a,b in points:
            if not all(map(math.isfinite,(a,b))) or not (-85<=a<=85 and -180<=b<=180):
                raise ValueError('WP 좌표가 유효하지 않습니다.')
        self.points=[tuple(map(float,p)) for p in points]
        self.start_position=(sample.latitude,sample.longitude)
        self.index=0
        self.active=True
        self.awaiting_choice=False
        self.message='WP 운항 중'
        self._reset_differentiators()

    def _reset_differentiators(self):
        self._previous=None
        self._previous_yaw=None
        self._cross_dps=0.
        self._yaw_rate=0.
        self._last_step_at=None
        self._last_fix=None

    def stop(self, reason='운항 중지'):
        self.active=False
        self.awaiting_choice=False
        self.message=reason
        self._reset_differentiators()

    def pause(self, reason='운항 일시 정지'):
        self.active=False
        self.message=reason
        self._reset_differentiators()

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
            self._reset_differentiators()
        else:
            self.stop('WP 임무 종료')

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
        waypoint_no=self.index+1
        target=self.points[self.index]
        to_target=relative_ne(pos,target)
        distance=math.hypot(*to_target)
        if distance <= self.gains.waypoint_radius_m:
            self.index+=1
            self._reset_differentiators()
            if self.index>=len(self.points):
                self.active=False
                self.awaiting_choice=True
                self.message='모든 WP 도달 · 반복/종료 선택 대기'
                return WPStep(distance_m=distance, waypoint_number=len(self.points),
                              status=self.message, arrived_final=True,valid=True)
            waypoint_no=self.index+1
            target=self.points[self.index]
            to_target=relative_ne(pos,target)
            distance=math.hypot(*to_target)
        origin=self.start_position if self.index==0 else self.points[self.index-1]
        leg=relative_ne(origin,target)
        leg_len=math.hypot(*leg)
        if leg_len < .05:
            # Duplicate/near-identical points are safely treated as direct target guidance.
            leg=to_target
            leg_len=max(.01,distance)
        tx,ty=leg[0]/leg_len,leg[1]/leg_len
        nx,ny=-ty,tx # left normal (East, North)
        point_disp=relative_ne(origin,pos)
        cross=point_disp[0]*nx+point_disp[1]*ny
        along=point_disp[0]*tx+point_disp[1]*ty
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
        # PD cross-track recapture while following the leg tangentially;
        # no stop/rotate stage. If already beyond the endpoint, steer directly
        # toward the waypoint until within the 1-m acceptance circle.
        if along>leg_len and distance>self.gains.waypoint_radius_m:
            tx,ty=to_target[0]/max(distance,.01),to_target[1]/max(distance,.01)
            nx,ny=-ty,tx
        correction=bound(-(self.gains.kp*cross+self.gains.kd*self._cross_dps),
                         -.8*self.gains.cruise_mps, .8*self.gains.cruise_mps)
        target_heading=(90-math.degrees(math.atan2(ty,tx)))%360
        heading_err=wrap_deg(target_heading-sample.yaw)
        # PD yaw correction -> existing W+Q/E single-bow mixing.
        yaw_rate_ref=self.gains.heading_kp*heading_err
        yaw_f=bound((yaw_rate_ref-self.gains.heading_kd*self._yaw_rate)/45.0,-.42,.42)
        # forward velocity tapers only near endpoint and sharp heading mismatch.
        forward_fraction=bound(distance/3.5,.20,1.0)
        forward_fraction*=bound(math.cos(math.radians(heading_err)),.25,1.0)
        # recovery: cross-track deviation > 1 m increases diagonal component
        # and reduces along-track speed, prioritising re-entry to nominal leg.
        if abs(cross)>1.0:
            forward_fraction*=.65
        # Convert lateral inertial correction to body sway (right-positive).
        # The vessel is yaw-stabilized near leg bearing; use bearing vs actual
        # yaw to avoid treating east/north correction as body-fixed at large turns.
        yaw_rad=math.radians(sample.yaw)
        body_right=(math.cos(yaw_rad),-math.sin(yaw_rad))
        c_e,c_n=nx*correction,ny*correction
        sway_mps=c_e*body_right[0]+c_n*body_right[1]
        cap=self.gains.speed_limit
        surge=round(cap*forward_fraction)
        sway=round(cap*bound(sway_mps/self.gains.cruise_mps,-.75,.75))
        yaw=round(cap*yaw_f)
        # Correction sign is naturally port/starboard for the existing protocol.
        status=('경로 복귀' if abs(cross)>1 else '경로 추종')
        return WPStep(surge,sway,yaw,cross,distance,waypoint_no,status,False,True)
