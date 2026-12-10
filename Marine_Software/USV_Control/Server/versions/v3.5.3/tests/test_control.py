import struct
import unittest
from control import ManualController, Settings


def axes_packet(packet):
    return struct.unpack('>iii', packet[4:16])


class MultiKeyTests(unittest.TestCase):
    def setUp(self):
        self.c = ManualController(Settings(2000, 100, 0.25, 100))
        self.c.set_enabled(True)

    def run_steps(self, n=25):
        for _ in range(n):
            self.c.step()
        return axes_packet(self.c.packet())

    def test_single_axis_buttons_maintain_original_signs(self):
        directions = {'W':(1,0,0), 'S':(-1,0,0), 'A':(0,-1,0),
                      'D':(0,1,0), 'Q':(0,0,-1), 'E':(0,0,1)}
        for key, sign in directions.items():
            with self.subTest(key=key):
                self.c.clear_keys()
                self.c.step()
                self.c.key_down(key)
                raw = self.run_steps(25)
                self.assertEqual(raw, tuple(2000 * v for v in sign))

    def test_forward_and_left_yaw_simultaneous(self):
        self.c.key_down('W')
        self.c.key_down('Q')
        surge, sway, yaw = self.run_steps()
        self.assertEqual((surge, sway, yaw), (2000, 0, -500))

    def test_forward_and_right_yaw_simultaneous(self):
        self.c.key_down('W')
        self.c.key_down('E')
        self.assertEqual(self.run_steps(), (2000, 0, 500))

    def test_release_one_preserves_other(self):
        self.c.key_down('W')
        self.c.key_down('Q')
        self.run_steps(25)
        self.c.key_up('Q')
        self.assertEqual(self.run_steps(1), (2000, 0, 0))
        self.c.key_up('W')
        self.assertEqual(self.run_steps(1), (0, 0, 0))

    def test_triple_key_is_ignored(self):
        for key in 'WAQ': self.c.key_down(key)
        self.assertEqual(self.c.pressed, {'W','A'})
        self.assertEqual(self.run_steps(), (2000, -500, 0))
        # With two keys down, even a third yaw key cannot change the trajectory.
        self.c.key_down('E')
        self.assertEqual(self.run_steps(), (2000, -500, 0))
        # Releasing an active key is effective; an earlier ignored key is NOT
        # secretly activated until it is deliberately pressed again.
        self.c.key_up('A')
        self.assertEqual(self.run_steps(), (2000,0,0))
        self.assertEqual(self.c.pressed, {'W'})

    def test_reverse_heading_corrected(self):
        self.c.key_down('S'); self.c.key_down('Q')
        self.assertEqual(self.run_steps(), (-2000,0,500))
        self.c.key_up('Q')
        self.assertEqual(self.run_steps(), (-2000,0,0))

    def test_no_global_throttle_reduction_when_secondary_key_pressed(self):
        self.c.key_down('W')
        self.run_steps()
        self.assertEqual(self.c.surge, 2000)
        self.c.key_down('Q')
        self.run_steps(1)
        self.assertEqual(self.c.surge, 2000)
        self.assertEqual(self.c.heading, -500)
        self.c.key_up('Q')
        self.c.key_down('A')
        self.run_steps(1)
        self.assertEqual(self.c.surge, 2000)
        self.assertEqual(self.c.sway, -500)

    def test_opposite_buttons_cancel_without_blocking_other_axis(self):
        for key in 'WSQ': self.c.key_down(key)
        self.assertEqual(self.c.pressed, {'W','S'})
        self.assertEqual(self.run_steps(), (0, 0, 0))
        self.c.key_down('E')
        self.assertEqual(self.run_steps(1), (0, 0, 0))

    def test_gain_ramp_and_limit(self):
        self.c.key_down('W')
        self.assertEqual(self.run_steps(1), (100, 0, 0))
        self.assertEqual(self.run_steps(1), (200, 0, 0))
        self.assertEqual(self.run_steps(100), (2000, 0, 0))

    def test_stop_latches_and_discards_pressed_keys(self):
        self.c.key_down('W')
        self.run_steps(5)
        self.c.emergency_stop()
        self.assertEqual(self.run_steps(5), (0, 0, 0))
        self.assertEqual(self.c.packet()[3], 0)
        self.c.set_enabled(True)
        self.assertEqual(self.run_steps(1), (0, 0, 0))

    def test_original_single_axis_negative_limit_gain_sign(self):
        self.c.key_down('Q')
        self.run_steps(25)
        self.assertEqual(struct.unpack('>ii', self.c.packet()[23:31]), (-2000, -100))
        self.c.clear_keys()
        self.c.step()
        self.c.key_down('W')
        self.c.key_down('Q')
        self.run_steps(25)
        self.assertEqual(struct.unpack('>ii', self.c.packet()[23:31]), (2000, 100))

    def test_neutral_packet_includes_relay_and_esc(self):
        self.c.relay = True
        self.c.esc = True
        self.assertEqual(self.run_steps(1), (0, 0, 0))
        self.assertEqual(self.c.packet()[21:23], b'\x01\x01')
        self.assertEqual(struct.unpack('>ii', self.c.packet()[23:31]), (0, 0))

    def test_settings_reject_invalid(self):
        for cfg in (Settings(0,1,.25,100), Settings(2000,0,.25,100),
                    Settings(2000,1,3,100), Settings(2000,1,.25,5)):
            with self.assertRaises(ValueError): cfg.validate()


if __name__ == '__main__':
    unittest.main()
