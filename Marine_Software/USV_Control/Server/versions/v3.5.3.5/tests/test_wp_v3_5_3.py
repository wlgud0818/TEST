import unittest, struct, time, math
from dataclasses import replace
from wp_guidance import WPController, WPGains, NavSample, move_ne, wrap_deg
from protocol import (TelemetryParser, Telemetry, PrecisePosition, decode_precise_position,
                      PRECISION_SIZE)
from control import Settings

HOME = (35.1132889,129.0462189)
def p(e,n):return move_ne(HOME,e,n)
def nav(e=0,n=0,yaw=0,t=0,speed=0,valid=True):
    return NavSample(*p(e,n),yaw,valid,t,speed)

def aligned(controller, lat, lon, begin, yaw):
    for t in (begin,begin+.1,begin+1,begin+2.9,begin+3.1):
        controller.step(NavSample(lat,lon,yaw,True,t,.08),now=t)

class EveryLegAlignment(unittest.TestCase):
    def test_v353_reference_settings(self):
        g=WPGains();self.assertEqual(g.vessel_mass_kg,1500)
        self.assertEqual(g.turn_heading_tolerance_deg,5)
        self.assertEqual(g.turn_settle_s,3)
        self.assertEqual(g.xte_target_m,3)
        self.assertEqual(g.waypoint_radius_m,4)
        self.assertEqual(g.speed_limit,3600)
        self.assertEqual(Settings().speed_limit,3600)
    def test_initial_wp_requires_alignment(self):
        c=WPController(); c.start([p(0,30)],nav(),now=0)
        self.assertEqual(c.phase,'align')
        self.assertEqual(c.turn_heading,0)
        for t in (.1,1,2.9):
            step=c.step(nav(t=t,yaw=4.9),now=t)
            self.assertEqual(c.phase,'align')
        step=c.step(nav(t=3.2,yaw=4.9),now=3.2)
        self.assertEqual(c.phase,'follow')
        self.assertEqual(step.surge,0) # next tick starts surge
        self.assertGreater(c.step(nav(t=3.3,yaw=0),now=3.3).surge,0)
    def test_alignment_timer_resets_outside_5_degrees(self):
        c=WPController();c.start([p(0,30)],nav(),now=0)
        c.step(nav(t=.1,yaw=4.9),now=.1)
        c.step(nav(t=2.9,yaw=5.1),now=2.9)
        self.assertEqual(c.phase,'align')
        c.step(nav(t=4.9,yaw=4),now=4.9)
        self.assertEqual(c.phase,'align')
        c.step(nav(t=8.0,yaw=4),now=8.0)
        self.assertEqual(c.phase,'follow')
    def test_second_wp_even_zero_degree_turn_always_aligns(self):
        c=WPController(); c.start([p(0,20),p(0,40)],nav(),now=0)
        aligned(c,*HOME,.1,0)
        self.assertEqual(c.phase,'follow')
        nxt=c.step(nav(n=18.7,t=4),now=4)
        self.assertEqual(c.index,1)
        self.assertIn(c.phase,('brake','align'))
        self.assertEqual(nxt.surge,0) if c.phase=='align' else None
    def test_1m_sway_zero_3m_reentry_on(self):
        c=WPController();c.start([p(0,50)],nav(),now=0)
        aligned(c,*HOME,.1,0)
        within=c.step(nav(e=2.9,n=8,t=4),now=4)
        self.assertEqual(within.status,'경로 추종')
        self.assertEqual(within.sway,0)
        outside=c.step(nav(e=3.2,n=9,t=4.1),now=4.1)
        self.assertEqual(outside.status,'경로 복귀')
        self.assertEqual(outside.sway,0)  # yaw-guided instead of high-thrust diagonal
        self.assertNotEqual(outside.yaw,0)
    def test_overshoot_same_wp_does_not_advance_or_runaway(self):
        c=WPController();c.start([p(0,15),p(0,30)],nav(),now=0)
        aligned(c,*HOME,.1,0)
        out=c.step(nav(e=4,n=16,t=4,speed=.8),now=4)
        self.assertEqual(c.index,0)
        self.assertEqual(c.phase,'brake')
        self.assertEqual(out.yaw,0)
    def test_on_timeout_align_resume_low_speed(self):
        c=WPController(WPGains(turn_timeout_s=5))
        c.start([p(30,0)],nav(),now=0)
        stop=c.step(nav(t=5.01,yaw=0),now=5.01)
        self.assertEqual(c.phase,'follow')
        self.assertIn('시간 초과',stop.status)
        forward=c.step(nav(t=5.1,yaw=0),now=5.1)
        self.assertLessEqual(forward.surge,round(3600*.30))
    def test_invalid_nav_pauses(self):
        c=WPController();c.start([p(0,30)],nav(),now=0)
        cmd=c.step(nav(t=.1,valid=False),now=.1)
        self.assertFalse(c.active)
        self.assertEqual((cmd.surge,cmd.sway,cmd.yaw),(0,0,0))

class WaypointDiagnostics(unittest.TestCase):
    def test_legacy_log_columns_and_wp_diag_file(self):
        from tempfile import TemporaryDirectory
        from pathlib import Path
        from data_logger import DataLogger
        with TemporaryDirectory() as d:
            r=DataLogger(Path(d))
            path=r.start(monotonic=0)
            r.wp_snapshot(step={'phase':'align','wp':1,'status':'WP 헤딩 정렬',
                 'cte':0.3,'distance':15,'surge':0,'sway':0,'yaw':1200},
                 target_heading=90,measured_heading=87,limit=3600)
            r.stop()
            self.assertIn('waypoint_count',path.read_text().splitlines()[3])
            other=(path.parent/'wp_control.tsv').read_text()
            self.assertIn('heading_error_deg',other)
            self.assertIn('\t3\t0.3000000',other)

class PrecisionInterop(unittest.TestCase):
    def test_mix_B1_B2_stream_fragmentation(self):
        from protocol import manual_packet
        b1=b'\xff\xff\x7e\xb1'+struct.pack('>11f',
            35.1132889,129.0462189,.5,45.,0.,0.,0.,28.,0.,20.,0.)+bytes((65,0))+b'\xff\xff\xfe\x0d\x0a'
        b2=b'\xff\xff\x7e\xb2'+struct.pack('>ddfB',
            35.1132889123,129.0462189234,.5,65)+b'\xff\xff\xfe\x0d\x0a'
        self.assertEqual(len(b1),55);self.assertEqual(len(b2),PRECISION_SIZE)
        parser=TelemetryParser();msgs=[]
        # Test replay with irregular fragments separately, no typo in data generator.
        parser=TelemetryParser();msgs=[];stream=(b1+b2)*2
        for n in range(0,len(stream),7):msgs.extend(parser.feed_messages(stream[n:n+7]))
        self.assertEqual(len(msgs),4)
        self.assertIsInstance(msgs[0],Telemetry)
        self.assertIsInstance(msgs[1],PrecisePosition)
        self.assertAlmostEqual(msgs[1].longitude,129.0462189234,places=10)
        self.assertNotEqual(msgs[0].longitude,msgs[1].longitude)

if __name__=='__main__':unittest.main()
