import unittest
import math
from wp_guidance import WPController,WPGains,NavSample,move_ne,relative_ne
from protocol import manual_packet,stop_packet

HOME=(35.075326,129.084603)
def nav(e=0,n=0,yaw=0,t=0,fix=True):
    return NavSample(*move_ne(HOME,e,n),yaw,fix,t)

class WPControlTest(unittest.TestCase):
    def test_start_requires_fresh_ins_and_fix(self):
        c=WPController()
        with self.assertRaises(ValueError): c.start([HOME],None,now=3)
        with self.assertRaises(ValueError): c.start([HOME],nav(t=0,fix=False),now=0)
        with self.assertRaises(ValueError): c.start([HOME],nav(t=0),now=2)
        with self.assertRaises(ValueError): c.start([],nav(t=0),now=0)

    def test_2m_arrival_immediately_advance(self):
        c=WPController()
        pts=[move_ne(HOME,0,5),move_ne(HOME,10,5)]
        c.start(pts,nav(t=0),now=0)
        cmd=c.step(nav(e=0,n=3.4,t=0),now=0)
        self.assertEqual(cmd.waypoint_number,2)
        self.assertTrue(c.active)
        self.assertEqual(cmd.status,'WP 정지 중') # 90-degree turn triggers stop
        self.assertEqual(cmd.yaw,0)
        self.assertFalse(cmd.arrived_final)

    def test_end_wait_and_repeat_returns_to_wp1(self):
        c=WPController()
        pts=[move_ne(HOME,0,5),move_ne(HOME,0,15)] # straight: no stop phase
        c.start(pts,nav(t=0),now=0)
        c.step(nav(n=5,t=0),now=0)
        done=c.step(nav(n=15,t=.1),now=.1)
        self.assertTrue(done.arrived_final)
        self.assertFalse(c.active)
        self.assertTrue(c.awaiting_choice)
        self.assertEqual((done.surge,done.sway,done.yaw),(0,0,0))
        c.decide(True,nav(n=15,t=.2),now=.2)
        self.assertEqual(c.index,0)
        self.assertTrue(c.active)
        self.assertAlmostEqual(c.start_position[0],pts[-1][0])
        # Return journey is a 180-degree turn and must align while stopped.
        self.assertEqual(c._phase,'align')
        back=c.step(nav(n=15,t=.3),now=.3)
        self.assertEqual(back.waypoint_number,1)
        self.assertGreater(back.distance_m,9.0)
        self.assertTrue(c.active)
        c.stop('시험 종료')
        self.assertFalse(c.active)
        c2=WPController()
        c2.start([pts[0]],nav(t=0),now=0)
        c2.step(nav(n=5,t=.1),now=.1)
        self.assertTrue(c2.awaiting_choice)
        c2.decide(False,nav(n=5,t=.2),now=.2)
        self.assertEqual(c2.message,'WP 임무 종료')

    def test_crosstrack_positive_left_generates_right_sway(self):
        c=WPController(WPGains())
        c.start([move_ne(HOME,0,25)],nav(),now=0)
        out=c.step(nav(e=-2.1,n=4,t=.1),now=.1)
        self.assertGreater(out.xte_m,2.0)
        self.assertGreater(out.sway,0)
        self.assertEqual(out.status,'경로 복귀')

    def test_crosstrack_negative_right_generates_left_sway(self):
        c=WPController()
        c.start([move_ne(HOME,0,25)],nav(),now=0)
        out=c.step(nav(e=2,n=4,t=.1),now=.1)
        self.assertLess(out.xte_m,-1.0)
        self.assertLess(out.sway,0)

    def test_missing_fix_stale_and_jump_stops(self):
        c=WPController()
        c.start([move_ne(HOME,0,25)],nav(),now=0)
        c.step(nav(t=0),now=0)
        result=c.step(nav(t=.0),now=1.3)
        self.assertFalse(result.valid)
        self.assertFalse(c.active)
        c.start([move_ne(HOME,0,25)],nav(t=0),now=0)
        c.step(nav(t=0),now=0)
        result=c.step(nav(e=20,n=10,t=.1),now=.1)
        self.assertFalse(result.valid)
        self.assertFalse(c.active)

    def test_gains_limit_and_no_wp_more_than1000(self):
        with self.assertRaises(ValueError): WPGains(kp=-1).validate()
        with self.assertRaises(ValueError): WPGains(kd=999).validate()
        c=WPController()
        with self.assertRaises(ValueError): c.start([HOME]*1001,nav(),now=0)

    def test_packet_marker_and_wire_length(self):
        p=manual_packet(111,222,333,2000,1,True,True, wp_active=True)
        self.assertEqual(len(p),47)
        self.assertEqual(p[20],2)
        q=manual_packet(111,222,333,2000,1,True,True)
        self.assertEqual(q[20],0)
        self.assertEqual(len(stop_packet()),47)

    def test_wrap_deg_and_position_geometry(self):
        from wp_guidance import wrap_deg
        self.assertAlmostEqual(wrap_deg(359),-1)
        self.assertAlmostEqual(wrap_deg(-359),1)
        loc=move_ne(HOME,123,456)
        east,north=relative_ne(HOME,loc)
        self.assertAlmostEqual(east,123,delta=.02)
        self.assertAlmostEqual(north,456,delta=.02)
