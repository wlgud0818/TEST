"""Regression: all requested manual combos, route points, and 10 Hz TXT logs."""
from datetime import datetime, timezone
from pathlib import Path
from tempfile import TemporaryDirectory
import struct
import unittest

from control import ManualController, Settings
from data_logger import DataLogger, COLUMNS
from map_view import mercator, inverse_mercator
from protocol import decode_telemetry, manual_packet, Telemetry, COMMAND_SIZE
from waypoints import WaypointList

NEUTRAL = 32767


def client_v2_reference_mixer(s, w, h, limit):
    """Mirror companion Navigation v3.3.1 mixer, not the prior same-side mixer."""
    cap = min(32767, abs(int(limit)))
    def clamp(x): return max(-cap, min(cap, int(x)))
    s, w, h = map(clamp, (s, w, h))
    if s:
        delta = [s]*4
        if w:
            pair=(0,1) if ((s > 0) == (w < 0)) else (2,3)
            for index in pair:
                delta[index] -= (1 if s > 0 else -1)*min(abs(s),abs(w))
        if h:
            delta[0 if h < 0 else 3] -= (1 if s > 0 else -1)*min(abs(s),abs(h))
    else:
        delta = [-w+h,w+h,-w-h,w-h]
    return tuple(NEUTRAL + clamp(x) for x in delta)


class CommandCompatibility(unittest.TestCase):
    def setUp(self):
        self.controller = ManualController(Settings(2000, 100, .25, 100))
        self.controller.set_enabled(True)

    def execute(self, keys):
        self.controller.clear_keys()
        self.controller.step()
        for k in keys: self.controller.key_down(k)
        for _ in range(25): self.controller.step()
        packet = self.controller.packet()
        self.assertEqual(len(packet), COMMAND_SIZE)
        axes = struct.unpack('>iii', packet[4:16])
        speed_limit = struct.unpack('>i', packet[23:27])[0]
        return axes, client_v2_reference_mixer(*axes, speed_limit)

    def test_all_ten_requested_combinations(self):
        examples = {
            'WQ': ((2000,0,-500), (34267,34767,34767,34767)),
            'WE': ((2000,0,500), (34767,34767,34767,34267)),
            # Reverse: flip WIRE yaw so the operator-requested turn direction
            # remains consistent when the same v2 client reduces bow thrust.
            'SQ': ((-2000,0,500), (30767,30767,30767,31267)),
            'SE': ((-2000,0,-500), (31267,30767,30767,30767)),
            'WA': ((2000,-500,0), (34267,34267,34767,34767)),
            'WD': ((2000,500,0), (34767,34767,34267,34267)),
            'SA': ((-2000,-500,0), (30767,30767,31267,31267)),
            'SD': ((-2000,500,0), (31267,31267,30767,30767)),
        }
        for keys, (expected_axes, expected_motors) in examples.items():
            with self.subTest(keys=keys):
                axes, motors = self.execute(keys)
                self.assertEqual(axes, expected_axes)
                self.assertEqual(motors, expected_motors)

    def test_only_one_bow_thruster_reduces_on_forward_turn(self):
        baseline=(34767,)*4
        for keys, index in [('WQ',0), ('WE',3)]:
            with self.subTest(keys=keys):
                _, motors=self.execute(keys)
                self.assertEqual([i for i in range(4) if motors[i]!=baseline[i]], [index])
                self.assertTrue(motors[index] < baseline[index])

    def test_diagonal_keeps_two_forward_thrusters_at_full_command(self):
        baseline=(34767,)*4
        for keys in ('WA','WD'):
            with self.subTest(keys=keys):
                _, motors=self.execute(keys)
                self.assertEqual(sum(word==34767 for word in motors),2)
                self.assertEqual(sum(word==34267 for word in motors),2)

    def test_single_axis_original_signs_preserved(self):
        for keys, expected in [('Q',(0,0,-2000)), ('E',(0,0,2000)),
                               ('S',(-2000,0,0)), ('W',(2000,0,0))]:
            with self.subTest(keys=keys):
                self.assertEqual(self.execute(keys)[0], expected)

    def test_third_key_does_not_change_axes(self):
        for keys in ('WAQ', 'WDE', 'SAQ', 'SDE'):
            with self.subTest(keys=keys):
                self.controller.clear_keys()
                self.controller.step()
                for key in keys:
                    self.controller.key_down(key)
                self.assertEqual(self.controller.pressed, set(keys[:2]))
                for _ in range(25): self.controller.step()
                self.assertEqual(self.controller.heading, 0)
                self.assertTrue(all(30767 <= x <= 34767 for x in
                                    client_v2_reference_mixer(
                                        *struct.unpack('>iii', self.controller.packet()[4:16]), 2000)))

    def test_axis_release_not_disabling_other_pressed(self):
        self.controller.key_down('S')
        self.controller.key_down('Q')
        for _ in range(25): self.controller.step()
        self.controller.key_up('Q')
        self.assertEqual(self.controller.step(), (-2000,0,0))
        self.controller.key_up('S')
        self.assertEqual(self.controller.step(), (0,0,0))


class RouteTests(unittest.TestCase):
    def test_points_are_ordered_undo_clear(self):
        w = WaypointList()
        for point in [(35.1,129.1),(35.2,129.2),(35.3,129.3)]: w.add(*point)
        self.assertEqual(w.serialize(), '001:35.1000000,129.1000000;002:35.2000000,129.2000000;003:35.3000000,129.3000000')
        self.assertEqual(w.undo(), (35.3,129.3))
        self.assertTrue(w.clear())
        self.assertEqual(w.points, [])

    def test_lat_lon_validation(self):
        w = WaypointList(max_points=1)
        for lat, lon in [(99,0),(0,float('nan')),(-89,0),(0,200)]:
            with self.assertRaises(ValueError): w.add(lat,lon)
        w.add(35.1, 129.1)
        with self.assertRaises(ValueError): w.add(35.2,129.2)

    def test_map_projection_roundtrip(self):
        for lat,lon,z in [(35.2,129.0,15),(0,0,3),(-25.2,-50.1,18)]:
            x,y=mercator(lat,lon,z)
            res=inverse_mercator(x,y,z)
            self.assertAlmostEqual(res[0],lat,places=6)
            self.assertAlmostEqual(res[1],lon,places=6)


class RecordingTests(unittest.TestCase):
    def test_timestamp_folders_10hz_rows_and_ordered_points(self):
        with TemporaryDirectory() as temp:
            rec = DataLogger(temp)
            start = datetime(2026,11,12,14,30,55,tzinfo=timezone.utc)
            path = rec.start(now=start, monotonic=0.0)
            self.assertEqual(path.relative_to(temp).as_posix(), '2026-11-12/14-30-55/log.txt')
            points = [(35.1234567,129.2345678),(35.0,128.0)]
            tel = Telemetry(35.1,129.1,1.2,10.1,2.2,3.3,200.0,24.0,3.0,30.0,2.0,12,0)
            self.assertTrue(rec.sample_due(0.0,tel,telemetry_age_s=.0,ordered_points=points,timestamp=start))
            self.assertFalse(rec.sample_due(.09,tel,telemetry_age_s=.09,ordered_points=points,timestamp=start))
            self.assertTrue(rec.sample_due(.1,tel,telemetry_age_s=.1,ordered_points=points,timestamp=start))
            rec.event('WAYPOINT_ADD 35.0,128.0',tel,telemetry_age_s=.1,
                      ordered_points=points,timestamp=start)
            self.assertTrue(rec.sample_due(.2,None,telemetry_age_s=9.2,
                                           ordered_points=points,timestamp=start))
            rec.stop()
            rows=path.read_text(encoding='utf-8').splitlines()
            self.assertEqual(rows[3].split('\t'),list(COLUMNS))
            parsed=[dict(zip(COLUMNS,line.split('\t'))) for line in rows[4:]]
            self.assertEqual([r['event'] for r in parsed],['','','WAYPOINT_ADD 35.0,128.0',''])
            self.assertNotIn('record_type', COLUMNS)
            self.assertNotIn('connected', COLUMNS)
            self.assertEqual(parsed[0]['waypoint_count'], '2')
            self.assertEqual(parsed[0]['waypoints_ordered'],
                             '001:35.1234567,129.2345678;002:35.0000000,128.0000000')
            self.assertEqual(parsed[-1]['latitude'],'--')
            self.assertEqual(parsed[-1]['telemetry_age_s'],'9.2000000')
            self.assertEqual(rec.count,3)

    def test_duplicate_session_names_and_missed_tick(self):
        with TemporaryDirectory() as temp:
            moment=datetime(2026,11,12,1,2,3)
            a=DataLogger(temp); p1=a.start(now=moment,monotonic=100); a.stop()
            b=DataLogger(temp); p2=b.start(now=moment,monotonic=100)
            self.assertNotEqual(p1,p2)
            self.assertEqual(p2.parent.name,'01-02-03_001')
            self.assertTrue(b.sample_due(100.31,None,telemetry_age_s=None,ordered_points=[]))
            self.assertFalse(b.sample_due(100.32,None,telemetry_age_s=None,ordered_points=[]))
            self.assertTrue(b.sample_due(100.41,None,telemetry_age_s=None,ordered_points=[]))
            b.stop()


if __name__ == '__main__': unittest.main()
