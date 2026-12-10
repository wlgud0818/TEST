import math
import struct
import unittest

from control import ManualController, Settings
from map_view import mercator, inverse_mercator
from protocol import manual_packet
from receiver_mixer import NEUTRAL, from_manual_packet, thrust_words


class ReceiverCompatibilityTests(unittest.TestCase):
    def test_transmit_current_yaw_in_legacy_float_slot(self):
        controller = ManualController(Settings(2000, 100, .25, 100))
        controller.set_measured_yaw(123.5)
        controller.set_enabled(True)
        controller.key_down('W')
        for _ in range(25):
            controller.step()
        packet = controller.packet()
        self.assertEqual(len(packet), 47)
        self.assertAlmostEqual(struct.unpack_from('>f', packet, 16)[0], 123.5)
        self.assertEqual(from_manual_packet(packet), (34767,)*4)

    def test_yaw_is_not_exposed_as_autopilot_target_when_not_surge(self):
        controller = ManualController(Settings(2000, 100, .25, 100))
        controller.set_measured_yaw(70.)
        controller.set_enabled(True)
        controller.key_down('Q')
        controller.step()
        self.assertEqual(struct.unpack_from('>f', controller.packet(), 16)[0], 0.)

    def test_w_q_four_thrust_words_rotate(self):
        p = manual_packet(1600, 0, -400, 2000, 100, reference_yaw=45)
        self.assertEqual(from_manual_packet(p), (33967, 33967, 34767, 34767))
        self.assertTrue(all(v > NEUTRAL for v in from_manual_packet(p)))

    def test_w_e_four_thrust_words_rotate(self):
        self.assertEqual(thrust_words(1600, 0, 400, 2000),
                         (34767, 34767, 33967, 33967))

    def test_w_only_four_thrust_words_identical(self):
        self.assertEqual(thrust_words(2000, 0, 0, 2000), (34767,)*4)

    def test_zero_has_all_neutral(self):
        self.assertEqual(thrust_words(0, 0, 0, 0), (NEUTRAL,)*4)

    def test_reverse_four_thrusters(self):
        self.assertEqual(thrust_words(-2000, 0, 0, -2000), (30767,)*4)

    def test_sign_of_speed_limit_is_not_direction(self):
        self.assertEqual(thrust_words(1000, 0, -200, -2000),
                         thrust_words(1000, 0, -200, 2000))

    def test_zero_and_axis_mix_bound_output(self):
        for combo in ((2000, 2000, 2000), (-2000,-2000,-2000),
                      (2000, 0, -2000), (0,0,0)):
            for word in thrust_words(*combo, speed_limit=2000):
                self.assertGreaterEqual(word, 30767)
                self.assertLessEqual(word, 34767)

    def test_short_packets_rejected_by_receiver_reference(self):
        with self.assertRaises(ValueError):
            from_manual_packet(b'\x00'*40)

    def test_invalid_yaw_rejected_for_wire(self):
        with self.assertRaises(ValueError):
            manual_packet(1,0,0,2000,1,reference_yaw=float('nan'))


class MapProjectionTests(unittest.TestCase):
    def test_geo_pixel_roundtrip(self):
        for lat, lon in ((35.075326,129.084603), (34.99291,128.675371),
                         (-15, -70), (0,0)):
            x,y = mercator(lat,lon,15)
            outlat,outlon = inverse_mercator(x,y,15)
            self.assertAlmostEqual(outlat,lat,places=6)
            self.assertAlmostEqual(outlon,lon,places=6)

    def test_heading_vector_orientation(self):
        for yaw, expected in ((0, (0,-1)), (90,(1,0)),
                              (180,(0,1)),(-90,(-1,0))):
            x = math.sin(math.radians(yaw))
            y = -math.cos(math.radians(yaw))
            self.assertAlmostEqual(x,expected[0],places=8)
            self.assertAlmostEqual(y,expected[1],places=8)


if __name__ == '__main__':
    unittest.main()
