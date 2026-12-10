"""v3.4.1 regression tests: heading hold / waypoint input / real companion allocations."""
import math
import struct
import time
import unittest
from control import ManualController, Settings
from waypoints import parse_ordered_coordinates, WaypointList
from protocol import manual_packet
from test_v3 import client_v2_reference_mixer


def initialized(keys, yaw=35., settings=None):
    c=ManualController(settings or Settings(2000, 200, .25, 100))
    c.set_enabled(True)
    c.set_measured_yaw(yaw, now=10.0)
    for k in keys: c.key_down(k)
    for tick in range(10): c.step(now=10.01 + tick*.01)
    return c

class DiagonalTest(unittest.TestCase):
    def test_forward_diagonal_balances_port_and_starboard(self):
        for keys,expect in [('WA',(34267,34267,34767,34767)),
                            ('WD',(34767,34767,34267,34267))]:
            with self.subTest(keys=keys):
                c=initialized(keys)
                self.assertEqual(client_v2_reference_mixer(*struct.unpack('>iii',c.packet()[4:16]),2000),expect)
                # If thrust geometry is symmetric: equal total longitudinal forces
                t=tuple(x-32767 for x in expect)
                self.assertEqual(t[0]+t[2],t[1]+t[3])

    def test_backward_diagonal_reverses_pair(self):
        for keys,expect in [('SA',(30767,30767,31267,31267)),
                            ('SD',(31267,31267,30767,30767))]:
            with self.subTest(keys=keys):
                c=initialized(keys)
                self.assertEqual(client_v2_reference_mixer(*struct.unpack('>iii',c.packet()[4:16]),-2000),expect)

    def test_single_bow_turn_unchanged(self):
        for keys,expect in [('WQ',(34267,34767,34767,34767)),
                            ('WE',(34767,34767,34767,34267))]:
            c=initialized(keys)
            self.assertEqual(client_v2_reference_mixer(*struct.unpack('>iii',c.packet()[4:16]),2000),expect)

class HoldTest(unittest.TestCase):
    def test_heading_sign_and_no_yaw_reference_autopilot(self):
        c=initialized('W',yaw=100)
        self.assertAlmostEqual(c.hold_reference,100)
        c.set_measured_yaw(103,now=10.2)
        self.assertLess(c.step(now=10.21)[2],0)  # port correction
        self.assertEqual(struct.unpack_from('>f',c.packet(),16)[0],103.0)
        c.set_measured_yaw(97,now=10.4)
        self.assertGreater(c.step(now=10.41)[2],0) # starboard correction

    def test_wraparound_and_manual_override(self):
        self.assertEqual(ManualController.angle_error(359,1),-2)
        self.assertEqual(ManualController.angle_error(1,359),2)
        c=initialized('W',yaw=359.)
        c.set_measured_yaw(1, now=10.2)
        self.assertLess(c.step(now=10.21)[2],0)
        c.key_down('Q')
        self.assertLess(c.step(now=10.22)[2],0)
        self.assertIsNone(c.hold_reference)
        c.key_up('Q')
        c.step(now=10.23)
        self.assertAlmostEqual(c.hold_reference,1)

    def test_no_ins_no_correction_manual_still_works(self):
        c=initialized('WA')
        c.invalidate_yaw()
        self.assertEqual(c.step(now=10.5),(2000,-500,0))
        self.assertIsNone(c.hold_reference)

    def test_stale_ins_disables_hold(self):
        c=initialized('W')
        c.set_measured_yaw(50,now=10.2)
        self.assertNotEqual(c.step(now=10.21)[2],0)
        self.assertEqual(c.step(now=11.0)[2],0)
        self.assertIsNone(c.hold_reference)

    def test_explicit_disable(self):
        c=initialized('W')
        c.set_heading_hold_enabled(False)
        c.set_measured_yaw(40,now=10.2)
        self.assertEqual(c.step(now=10.21)[2],0)

    def test_reverse_corrects_with_opposite_wire_sign(self):
        c=initialized('S',yaw=35)
        c.set_measured_yaw(37,now=10.2)
        self.assertGreater(c.step(now=10.21)[2],0)

class BulkCoordinateTest(unittest.TestCase):
    def test_ordered_input_and_trailing_delimiter(self):
        self.assertEqual(parse_ordered_coordinates(' 1:35.101,129.1; 2:35.102,129.2;'),
                         [(35.101,129.1),(35.102,129.2)])

    def test_invalid_input_rejected_atomically(self):
        for value in ('', '1:35,129;3:35,130', '1:95,129;', '1:abc,130',
                      '1:35,129;2:35,129;', '2:35,129;', '1:35,180.5', '1:35.0,129;garbage'):
            if value=='1:35,129;2:35,129;':
                continue  # duplicated coordinates are permitted
            with self.subTest(value=value), self.assertRaises(ValueError):
                parse_ordered_coordinates(value)

    def test_max_count(self):
        with self.assertRaises(ValueError):
            parse_ordered_coordinates('1:35,129;2:35,130',max_points=1)

if __name__ == '__main__': unittest.main()
