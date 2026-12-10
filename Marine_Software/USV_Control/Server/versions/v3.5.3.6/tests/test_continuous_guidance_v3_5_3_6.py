"""v3.5.3.6 regression: continuous CTE steering, finite re-align, safety.
These are generated command/state tests, not physical vessel acceptance tests.
"""
import unittest
from wp_guidance import WPController,WPGains,NavSample,move_ne,wrap_deg

ORIGIN=(35.1131831,129.0458761)
def point(e,n):return move_ne(ORIGIN,e,n)
def sample(e,n,heading,t,speed=.08):return NavSample(*point(e,n),heading,True,t,speed)
def northbound():
    c=WPController();c.start([point(0,40)],sample(0,0,0,0),now=0)
    for t in (.1,1.,2.,3.2):c.step(sample(0,0,0,t),now=t)
    assert c.phase=='follow'
    return c

class ContinuousGuidanceTests(unittest.TestCase):
    def test_correction_begins_before_3m(self):
        c=northbound()
        s=c.step(sample(1.6,12,0,4),now=4)
        self.assertEqual(s.status,'경로 추종')
        self.assertEqual(s.sway,0)
        self.assertGreater(s.surge,0)
        self.assertLess(s.yaw,0) # starboard-of-north leg -> turn port
        self.assertLess(c.current_target_heading,360)
        self.assertGreater(abs(wrap_deg(c.current_target_heading)),1)
    def test_bias_grows_with_cte(self):
        a=northbound();b=northbound()
        lo=a.step(sample(1,10,0,4),now=4)
        hi=b.step(sample(2.5,10,0,4),now=4)
        self.assertLess(hi.yaw,lo.yaw)
    def test_recovery_has_continuous_heading_curve(self):
        c=northbound()
        a=c.step(sample(-3.2,10,0,4),now=4)
        self.assertEqual(a.status,'경로 복귀')
        self.assertGreater(a.yaw,0)
        self.assertEqual(a.sway,0)
        self.assertLessEqual(a.surge,1980)
        self.assertGreater(wrap_deg(c.current_target_heading),10)
    def test_moderate_20deg_deviation_not_turn_loop(self):
        c=northbound()
        c.step(sample(0,10,20,4),now=4)
        b=c.step(sample(0,10,20,5),now=5)
        self.assertEqual(c.phase,'follow')
        self.assertGreater(b.surge,0)
        self.assertEqual(c.heading_realign_count,0)
    def test_true_near_90deg_deviation_is_neutral_stop(self):
        c=northbound()
        s=c.step(sample(0,10,88,4),now=4)
        self.assertFalse(c.active)
        self.assertEqual((s.surge,s.sway,s.yaw),(0,0,0))
        self.assertIn('선수각 심각한 이탈',s.status)
    def test_cte_6m_abort_in_align_not_bypassed(self):
        c=WPController();c.start([point(0,40)],sample(0,0,0,0),now=0)
        s=c.step(sample(-6.1,0,0,.1),now=.1)
        self.assertFalse(c.active)
        self.assertIn('CTE 6m',s.status)
        self.assertEqual((s.surge,s.sway,s.yaw),(0,0,0))
    def test_overshot_wp_never_infinite_align(self):
        c=WPController();c.start([point(0,20)],sample(0,0,0,0),now=0)
        for t in (.1,1.,2.,3.2):c.step(sample(0,0,0,t),now=t)
        first=c.step(sample(5,23,0,4),now=4)
        self.assertEqual(c.phase,'align')
        self.assertIn('1회',first.status)
        desired=c.turn_heading
        for t in (4.1,5.1,6.1,7.2):c.step(sample(5,23,desired,t),now=t)
        self.assertEqual(c.phase,'follow')
        second=c.step(sample(5,23,desired,7.3),now=7.3)
        self.assertEqual(c.phase,'follow')
        self.assertEqual(c.turn_count,2) # first start + one rescue only
        self.assertGreaterEqual(second.surge,0)
    def test_preserve_four_metre_acceptance_and_defaults(self):
        g=WPGains()
        self.assertEqual((g.waypoint_radius_m,g.speed_limit,g.kp,g.kd),(4,3600,1.,.2))
        self.assertEqual(g.xte_target_m,3.)
        g.validate()

if __name__=='__main__':unittest.main()

class FiniteSteeringSafetyTests(unittest.TestCase):
    def test_persistent_unrecoverable_steering_times_out_neutral(self):
        c=northbound()
        # Deviate enough to call pure yaw, but below hard safety angular stop.
        a=c.step(sample(0,10,60,4),now=4)
        self.assertEqual(c.phase,'follow')
        self.assertEqual(a.surge,0)
        b=c.step(sample(0,10,60,19.2),now=19.2)
        self.assertFalse(c.active)
        self.assertEqual((b.surge,b.sway,b.yaw),(0,0,0))
        self.assertIn('방향 회복 실패',b.status)
