import unittest
from wp_guidance import WPController, WPGains, NavSample, move_ne

HOME=(35.075326,129.084603)


def sample(t=0, speed_knots=0., e=0., n=0., yaw=0.):
    return NavSample(*move_ne(HOME,e,n),yaw,True,t,speed_knots)


class WP1500kgSpeedTests(unittest.TestCase):
    def test_vessel_dimensions_2m_acceptance_and_operating_limit(self):
        g=WPGains()
        self.assertEqual(g.vessel_length_m,4.350)
        self.assertEqual(g.vessel_beam_m,1.866)
        self.assertEqual(g.vessel_height_m,1.200)
        self.assertEqual(g.vessel_mass_kg,1500)
        self.assertEqual(g.waypoint_radius_m,2)
        self.assertEqual(g.xte_target_m,2)
        self.assertLessEqual(g.speed_hard_limit_kn,2)
        self.assertLess(g.cruise_mps,2*.514444)

    def test_2m_waypoint_gate(self):
        c=WPController()
        target=move_ne(HOME,0,8)
        c.start([target],sample(),now=0)
        cmd=c.step(sample(e=0,n=6.1,t=.1),now=.1)
        self.assertTrue(cmd.arrived_final)
        self.assertEqual((cmd.surge,cmd.sway,cmd.yaw),(0,0,0))
        self.assertTrue(c.awaiting_choice)

    def test_xte_2m_reentry_threshold(self):
        from wp_guidance import WPGains
        route=[move_ne(HOME,0,25)]
        c=WPController(WPGains())
        c.start(route,sample(),now=0)
        within=c.step(sample(t=.1,e=1.5,n=2),now=.1)
        self.assertEqual(within.status,'경로 추종')
        outside=c.step(sample(t=.2,e=2.2,n=2.4),now=.2)
        self.assertEqual(outside.status,'경로 복귀')
        self.assertNotEqual(outside.sway,0)

    def test_rmc_speed_governor_reduces_forward_thrust(self):
        target=move_ne(HOME,0,40)
        cmd=[]
        for sog in (.2,1.0,1.6,1.8,1.95):
            c=WPController()
            c.start([target],sample(speed_knots=sog),now=0)
            cmd.append(c.step(sample(t=.1,speed_knots=sog,n=2),now=.1).surge)
        self.assertEqual(cmd,sorted(cmd,reverse=True))
        self.assertGreater(cmd[0],cmd[-1])
        self.assertLess(cmd[-1],cmd[0]//3)

    def test_overspeed_stop_and_rearm_interlock(self):
        target=move_ne(HOME,0,40)
        c=WPController()
        with self.assertRaises(ValueError):
            c.start([target],sample(speed_knots=2.01),now=0)
        c.start([target],sample(speed_knots=0),now=0)
        c.step(sample(t=.1,speed_knots=0,n=.1),now=.1)
        result=c.step(sample(t=.2,speed_knots=2.02,n=.2),now=.2)
        self.assertFalse(c.active)
        self.assertEqual((result.surge,result.sway,result.yaw),(0,0,0))

    def test_telemetry_speed_knots_invalid_stops_wp(self):
        c=WPController()
        c.start([move_ne(HOME,0,20)],sample(),now=0)
        r=c.step(sample(t=.1,speed_knots=float('nan')),now=.1)
        self.assertFalse(r.valid)
        self.assertFalse(c.active)

if __name__=='__main__': unittest.main()
