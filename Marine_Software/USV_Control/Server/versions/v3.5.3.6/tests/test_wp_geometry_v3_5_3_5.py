"""v3.5.3.5: fixed WP-to-WP geometric CTE and 4-m WP arrival radius."""
import math
import unittest
from control import Settings
from wp_guidance import (WPGains, WPController, NavSample,
                         move_ne, cross_track_geometry)

HOME=(35.1132889, 129.0462189)
def p(e=0.,n=0.): return move_ne(HOME,e,n)
def nav(e,n,heading,t,sog=.08):
    return NavSample(*p(e,n),heading,True,t,sog)

def aligned(c,heading=0):
    for t in (.1,1.0,2.0,3.2):
        c.step(nav(0,0,heading,t),now=t)
    assert c.phase == 'follow'

class InitialDefaults(unittest.TestCase):
    def test_startup_values(self):
        s=Settings(); g=WPGains()
        self.assertEqual((s.speed_limit,s.speed_gain,s.combined_yaw_ratio),(3600,100,.50))
        self.assertEqual((g.kp,g.kd,g.waypoint_radius_m),(1.0,.20,4.0))
        self.assertEqual(g.xte_target_m,3.0)
        self.assertEqual(g.recovery_abort_m,6.0)
        s.validate();g.validate()

class TrueGeometricCTE(unittest.TestCase):
    def test_east_leg_signed_triangle_altitude(self):
        left,along,length=cross_track_geometry(p(0,0),p(20,0),p(10,3))
        self.assertAlmostEqual(left,3.,places=5)
        self.assertAlmostEqual(along,10.,places=5)
        self.assertAlmostEqual(length,20.,places=5)
        right,_,_=cross_track_geometry(p(0,0),p(20,0),p(10,-3))
        self.assertAlmostEqual(right,-3.,places=5)
    def test_north_leg_along_right_at_negative_cross(self):
        c,along,length=cross_track_geometry(p(0,0),p(0,30),p(2,12))
        self.assertAlmostEqual(c,-2.,places=5)
        self.assertAlmostEqual(along,12.,places=5)
        self.assertAlmostEqual(length,30.,places=5)
    def test_diagonal_triangle_altitude(self):
        c,along,length=cross_track_geometry(p(0,0),p(3,4),p(0,4))
        self.assertAlmostEqual(c,2.4,places=5)
        self.assertAlmostEqual(along,3.2,places=5)
        self.assertAlmostEqual(length,5.,places=5)
    def test_degenerate_segment(self):
        c,along,length=cross_track_geometry(p(3,4),p(3,4),p(9,10))
        self.assertAlmostEqual(c,0.)
        self.assertAlmostEqual(along,0.)
        self.assertAlmostEqual(length,0.)
    def test_infinite_line_cross_even_past_end(self):
        c,along,_=cross_track_geometry(p(0,0),p(10,0),p(15,2))
        self.assertAlmostEqual(c,2,places=5)
        self.assertAlmostEqual(along,15,places=5)

class WaypointStateConsistency(unittest.TestCase):
    def test_4m_acceptance(self):
        c=WPController();c.start([p(0,20),p(0,40)],nav(0,0,0,0),now=0)
        aligned(c)
        c.step(nav(0,15.8,0,4),now=4) # 4.2m from WP1: not arrived
        self.assertEqual(c.index,0)
        c.step(nav(0,16.1,0,4.1),now=4.1) # 3.9m: arrived at WP1
        self.assertEqual(c.index,1)
    def test_next_leg_starts_at_nominal_wp_not_arrival_fix(self):
        # WP1=20m North, WP2=20m East of WP1.
        c=WPController();c.start([p(0,20),p(20,20)],nav(0,0,0,0),now=0)
        aligned(c)
        s=c.step(nav(3,19,0,4),now=4)  # WP1 entered with 3.162m error
        self.assertEqual(c.index,1)
        self.assertEqual(c._leg_start, p(0,20))
        self.assertAlmostEqual(s.xte_m,-1.,places=3)  # E route, 1m to south
        # Re-align must not silently translate the planned segment.
        sample=nav(5,18,0,4.1)
        c.realign_current_waypoint(sample,now=4.1)
        self.assertEqual(c._leg_start,p(0,20))
        self.assertAlmostEqual(c.step(sample,now=4.2).xte_m,-2.,places=3)
    def test_correct_xte_after_following_same_leg(self):
        c=WPController();c.start([p(0,35)],nav(0,0,0,0),now=0)
        aligned(c)
        s=c.step(nav(2.5,12,0,4),now=4)
        self.assertEqual(s.status,'경로 추종')
        self.assertAlmostEqual(s.xte_m,-2.5,places=3)
    def test_3m_recovery_uses_fixed_line(self):
        c=WPController();c.start([p(0,35)],nav(0,0,0,0),now=0)
        aligned(c)
        self.assertEqual(c.step(nav(2.95,12,0,4),now=4).status,'경로 추종')
        self.assertEqual(c.step(nav(3.15,12.1,0,4.1),now=4.1).status,'경로 복귀')
    def test_final_arrival_has_true_xte_not_fake_zero(self):
        c=WPController();c.start([p(0,20)],nav(0,0,0,0),now=0)
        aligned(c)
        s=c.step(nav(2,17,0,4),now=4)
        self.assertTrue(s.arrived_final)
        self.assertAlmostEqual(s.xte_m,-2,places=3)
    def test_original_start_position_kept_for_first_wp(self):
        c=WPController();c.start([p(20,0)],nav(0,0,90,0),now=0)
        c.realign_current_waypoint(nav(0,2,90,.5),now=.5)
        self.assertEqual(c._leg_start,HOME)
        self.assertAlmostEqual(c.step(nav(0,2,90,.6),now=.6).xte_m,2,places=3)

if __name__=='__main__':unittest.main()

class WPPDIsConnected(unittest.TestCase):
    def _start(self,kp,kd, max_bias=12.):
        from dataclasses import replace
        c=WPController(replace(WPGains(),kp=kp,kd=kd,recovery_max_bias_deg=max_bias))
        c.start([p(0,50)],nav(0,0,0,0),now=0)
        aligned(c)
        return c
    def test_path_p_changes_cte_recovery_heading(self):
        low=self._start(.5,0.)
        high=self._start(1.,0.)
        sample=nav(-3.1,10,0,4) # positive cross (west of north leg)
        lo=low.step(sample,now=4)
        hi=high.step(sample,now=4)
        self.assertEqual((lo.status,hi.status),('경로 복귀','경로 복귀'))
        self.assertGreater(hi.yaw,lo.yaw)
    def test_path_d_changes_recovery_heading_when_drifting_outward(self):
        low=self._start(1.,0.,max_bias=20.)
        high=self._start(1.,.2,max_bias=20.)
        for c in (low,high):
            c.step(nav(-3.05,10,0,4),now=4)
        # Move westward away from nominal north-going line
        a=low.step(nav(-3.25,10.2,0,4.1),now=4.1)
        b=high.step(nav(-3.25,10.2,0,4.1),now=4.1)
        # Path D affects the LOS target even when the *client-compatible* Yaw
        # command is limited to preserve an 8% bow motor thrust margin.
        self.assertGreater(high.current_target_heading,low.current_target_heading)
        self.assertGreaterEqual(b.yaw,a.yaw)
