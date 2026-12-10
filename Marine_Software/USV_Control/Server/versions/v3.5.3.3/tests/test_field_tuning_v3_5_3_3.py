"""Focused regression for the 2026-11-24 WP3->WP4 sea-trial incident.

These are command-generation tests; there is no claim of measured motor torque.
"""
import sys
import unittest
from pathlib import Path
from wp_guidance import WPController, WPGains, NavSample, move_ne, wrap_deg

CLIENT = Path(__file__).resolve().parents[2] / 'Navigation_Manual_v3_4_3'
if CLIENT.is_dir():
    sys.path.append(str(CLIENT))
    from hardware import mix, NEUTRAL
else:
    from wp_mixer_reference import mix, NEUTRAL
HOME=(35.1133145,129.0463703)

def nav(e,n,yaw,now,sog=.1):
    return NavSample(*move_ne(HOME,e,n),yaw,True,now,sog)

def controller_west():
    c=WPController()
    c.start([move_ne(HOME,-40,0)],nav(0,0,270,0),now=0)
    for t in (.1,1.,2.,3.2):
        c.step(nav(0,0,270,t),now=t)
    assert c.phase=='follow'
    return c

class WP4FieldFailureRegression(unittest.TestCase):
    def test_original_diagonal_motor_words_reproduced(self):
        # WP4 field trace at 14:05:38.982: this is what actually went to the client.
        self.assertEqual([x-NEUTRAL for x in mix(2700,2700,-8,3600)],
                         [2692,2700,0,0])
    def test_new_cte_recovery_has_no_diagonal_saturation(self):
        c=controller_west()
        # Westward segment: 3.6m to port (south), steer clockwise back north.
        cmd=c.step(nav(2,-3.60,270,4),now=4)
        self.assertEqual(cmd.status,'경로 복귀')
        self.assertEqual(cmd.sway,0)
        self.assertLessEqual(cmd.surge,1728)
        self.assertGreater(cmd.yaw,0)
        self.assertLessEqual(abs(wrap_deg(c.current_target_heading-270)),12.0001)
        delta=[x-NEUTRAL for x in mix(cmd.surge,cmd.sway,cmd.yaw,3600)]
        # Unlike the original, all four motors remain powered for modest turn.
        self.assertGreater(min(delta),0)
        self.assertGreater(delta[0]+delta[1]+delta[2]+delta[3],0)
    def test_path_return_uses_hysteresis(self):
        c=controller_west()
        self.assertEqual(c.step(nav(0,-3.60,270,4),now=4).status,'경로 복귀')
        self.assertEqual(c.step(nav(0,-2.6,270,4.1),now=4.1).status,'경로 복귀')
        self.assertEqual(c.step(nav(0,-2.0,270,4.2),now=4.2).status,'경로 추종')
    def test_large_yaw_excursion_cuts_propulsion_first(self):
        c=controller_west()
        first=c.step(nav(2,-3.6,270,4),now=4)
        self.assertGreater(first.surge,0)
        trip=c.step(nav(2,-3.6,0,4.1),now=4.1)
        self.assertEqual((trip.surge,trip.sway,trip.yaw),(0,0,0))
        self.assertIn('재정렬',trip.status)
        self.assertEqual(c.index,0)
        self.assertIn(c.phase,('align','brake'))
        self.assertEqual(c._leg_start,HOME)  # the original 3m CTE reference stays intact
    def test_persistent_moderate_yaw_excursion_realigns(self):
        c=controller_west()
        a=c.step(nav(0,0,250,4),now=4) # west bearing 270, 20deg drift
        self.assertGreater(a.surge,0)
        b=c.step(nav(0,0,250,4.8),now=4.8)
        self.assertEqual((b.surge,b.sway,b.yaw),(0,0,0))
        self.assertIn(c.phase,('brake','align'))
    def test_6m_cte_aborts_instead_of_8m_runaway(self):
        c=controller_west()
        out=c.step(nav(2,-6.1,270,4),now=4)
        self.assertEqual((out.surge,out.sway,out.yaw),(0,0,0))
        self.assertFalse(c.active)
        self.assertIn('CTE 6m',out.status)
    def test_nominal_heading_and_arrival_radius_unchanged(self):
        c=controller_west()
        cmd=c.step(nav(-8,1.0,270,4),now=4)
        self.assertEqual(cmd.sway,0)
        self.assertEqual(cmd.waypoint_number,1)
        self.assertEqual(c.gains.waypoint_radius_m,2.)
        self.assertEqual(c.gains.xte_target_m,3.)
        self.assertEqual(c.gains.speed_limit,3600)
    def test_gains_reject_unsafe_recovery_configuration(self):
        from dataclasses import replace
        with self.assertRaises(ValueError):
            replace(WPGains(), recovery_abort_m=2).validate()

if __name__=='__main__':unittest.main()
