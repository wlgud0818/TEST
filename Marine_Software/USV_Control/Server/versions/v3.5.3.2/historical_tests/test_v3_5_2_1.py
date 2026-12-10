"""Release regression for 1,500kg design reference (not a hardware qualification)."""
import unittest
from wp_guidance import WPGains,WPController,NavSample,move_ne
from wp_vessel_simulation import VesselAssumptions
from dataclasses import replace

HOME=(35.075326,129.084603)

class MassAndCompatibilityTests(unittest.TestCase):
    def test_mass_dimensions_and_inertia(self):
        gains=WPGains(); model=VesselAssumptions()
        self.assertEqual(gains.vessel_mass_kg,1500.)
        self.assertEqual(model.mass_kg,1500.)
        self.assertAlmostEqual(model.izz_kgm2,2800.557,places=3)
        self.assertEqual((gains.vessel_length_m,gains.vessel_beam_m,gains.vessel_height_m),(4.350,1.866,1.200))

    def test_heavier_corner_braking_preserves_existing_wp_and_speed_rules(self):
        g=WPGains()
        self.assertEqual(g.corner_lookahead_m,12.0)
        self.assertEqual(g.corner_min_speed_fraction,.50)
        self.assertEqual(g.waypoint_radius_m,2.0)
        self.assertEqual(g.xte_target_m,2.0)
        self.assertEqual(g.turn_stop_threshold_deg,50.)
        self.assertEqual(g.turn_heading_tolerance_deg,10.)
        self.assertEqual(g.turn_settle_s,3.0)
        self.assertEqual(g.turn_timeout_s,45.)
        self.assertEqual(g.speed_hard_limit_kn,2.)
        g.validate()

    def test_1500kg_plant_acceleration_is_lower_at_equal_force(self):
        m_old=replace(VesselAssumptions(),mass_kg=500.)
        m_new=VesselAssumptions()
        self.assertAlmostEqual((1/m_new.mass_kg)/(1/m_old.mass_kg),1/3)
        self.assertAlmostEqual(m_new.izz_kgm2/m_old.izz_kgm2,3)

    def test_existing_47byte_command_and_55byte_telemetry_unchanged(self):
        import protocol
        self.assertEqual(len(protocol.manual_packet(0,0,0,2000,1)),47)
        self.assertEqual(protocol.TELEMETRY_SIZE,55)

    def test_wp_no_autostart_without_live_fix(self):
        ctl=WPController()
        target=move_ne(HOME,0,30)
        with self.assertRaises(ValueError):
            ctl.start([target],NavSample(*HOME,0.,False,0,0.0),now=0)
        self.assertFalse(ctl.active)

if __name__=='__main__': unittest.main()
