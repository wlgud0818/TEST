import unittest
import math
from wp_guidance import WPController,WPGains,NavSample,move_ne

HOME=(35.075326,129.084603)

def p(e,n): return move_ne(HOME,e,n)
def nav(e=0,n=0,yaw=0,t=0,spd=0): return NavSample(*p(e,n),yaw,True,t,spd)

def turning_route(degrees):
    # initial course north; right turn by degrees, 30m second leg
    a=math.radians(degrees)
    return [p(0,10),p(30*math.sin(a),10+30*math.cos(a))]

class FiftyDegreeDecision(unittest.TestCase):
    def test_49_degree_turn_remains_continuous(self):
        c=WPController()
        c.start(turning_route(49),nav(),now=0)
        s=c.step(nav(n=8.5,t=.1,yaw=0,spd=.6),now=.1)
        self.assertEqual(c.index,1)
        self.assertEqual(c._phase,'follow')
        self.assertNotEqual(s.status,'WP 정지 중')
        self.assertGreater(s.surge,0)
    def test_50_degree_inclusive_enters_brake(self):
        c=WPController()
        c.start(turning_route(50),nav(),now=0)
        s=c.step(nav(n=8.5,t=.1,spd=.8),now=.1)
        self.assertEqual(c.index,1)
        self.assertEqual(c._phase,'brake')
        self.assertEqual(s.status,'WP 정지 중')
        self.assertEqual(s.yaw,0)
        self.assertLess(abs(s.surge),2000)
    def test_brake_then_heading_then_depart_requires_settle(self):
        c=WPController()
        c.start(turning_route(90),nav(),now=0)
        s=c.step(nav(n=8.5,t=.1,spd=.8),now=.1)
        self.assertEqual(s.status,'WP 정지 중')
        for t in (.2,.5,1.,1.2):
            s=c.step(nav(n=8.5,t=t,spd=.1,yaw=0),now=t)
        self.assertEqual(c._phase,'align')
        self.assertGreater(abs(s.yaw),0) if s.status=='WP 헤딩 정렬' else None
        for t in (1.3,1.5,2.,2.2,3.,4.0,4.35):
            s=c.step(nav(n=8.5,t=t,spd=.1,yaw=90),now=t)
        self.assertEqual(c._phase,'follow')
        s=c.step(nav(n=8.5,e=.3,t=4.45,spd=.1,yaw=90),now=4.45)
        self.assertEqual(s.status,'경로 추종')
        self.assertGreater(s.surge,0)
    def test_timeout_during_alignment_departs_next_waypoint(self):
        g=WPGains(turn_timeout_s=5)
        c=WPController(g)
        c.start(turning_route(90),nav(),now=0)
        c.step(nav(n=8.5,t=.1,spd=.8),now=.1)
        for t in (.2, .6, 1.0):
            c.step(nav(n=8.5,t=t,spd=.1,yaw=0),now=t)
        self.assertEqual(c._phase,'align')
        z=c.step(nav(n=8.5,t=6.2,spd=.1,yaw=0),now=6.2)
        self.assertTrue(c.active)
        self.assertEqual(c._phase,'follow')
        self.assertIn('시간 초과',z.status)
        self.assertEqual(c.turn_alignment_timeouts,1)
        follow=c.step(nav(n=8.5,t=6.3,spd=.1,yaw=0),now=6.3)
        self.assertTrue(follow.valid)
        self.assertEqual(follow.waypoint_number,2)
        self.assertGreater(follow.surge,0)
        self.assertLessEqual(follow.surge,round(g.speed_limit*0.30))
        full=c.step(nav(n=8.5,t=9.3,spd=.1,yaw=0),now=9.3)
        self.assertGreater(full.surge,follow.surge)

    def test_heading_hold_requires_continuous_3_seconds_in_10_degree_band(self):
        c=WPController()
        self.assertEqual(c.gains.turn_heading_tolerance_deg,10)
        self.assertEqual(c.gains.turn_settle_s,3.0)
        c.start(turning_route(90),nav(),now=0)
        c.step(nav(n=8.5,t=.1,spd=.8),now=.1)
        for t in (.2,.5,1.0):
            c.step(nav(n=8.5,t=t,spd=.1,yaw=0),now=t)
        self.assertEqual(c._phase,'align')
        # 9.9 degrees is inside; 10.1 degrees must reset the hold timer.
        for t,y in [(1.1,80.1),(3.5,80.0),(3.6,79.9),(4.0,80.1),
                    (5.5,89.0),(6.8,91.0),(6.99,90.0)]:
            c.step(nav(n=8.5,t=t,spd=.1,yaw=y),now=t)
        self.assertEqual(c._phase,'align')
        c.step(nav(n=8.5,t=7.11,spd=.1,yaw=90),now=7.11)
        self.assertEqual(c._phase,'follow')

    def test_brake_timeout_still_fails_safe(self):
        c=WPController(WPGains(turn_timeout_s=5))
        c.start(turning_route(90),nav(),now=0)
        c.step(nav(n=8.5,t=.1,spd=.8),now=.1)
        z=c.step(nav(n=8.5,t=5.2,spd=.8),now=5.2)
        self.assertFalse(c.active)
        self.assertEqual((z.surge,z.sway,z.yaw),(0,0,0))

    def test_no_sensor_no_turn(self):
        c=WPController()
        c.start(turning_route(90),nav(),now=0)
        c.step(nav(n=8.5,t=.1,spd=.8),now=.1)
        z=c.step(NavSample(*p(0,8.5),float('nan'),True,.2,.1),now=.2)
        self.assertFalse(c.active)
        self.assertEqual(z.surge,0)
        self.assertEqual(z.yaw,0)
    def test_2m_wp_and_cte_limits_unchanged(self):
        c=WPController()
        self.assertEqual(c.gains.waypoint_radius_m,2.)
        self.assertEqual(c.gains.xte_target_m,2.)
        self.assertEqual(c.gains.speed_hard_limit_kn,2.)

if __name__=='__main__': unittest.main()
