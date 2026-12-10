"""Server heading offset regression; no hardware/network required."""
import math
import os
import sys
import time
import unittest
from unittest.mock import Mock
from dataclasses import replace

from heading_calibration import HeadingCalibration, parse_offset, wrap_heading
from wp_guidance import WPController, NavSample, WPGains, move_ne
from control import ManualController
from protocol import Telemetry


class HeadingCalibrationTests(unittest.TestCase):
    def test_range_sign_and_wrap(self):
        cal = HeadingCalibration()
        self.assertAlmostEqual(cal.correct(-29.324), -29.324)
        cal.apply('+12.500')
        self.assertAlmostEqual(cal.correct(-29.324), -16.824)
        cal.apply('15')
        self.assertAlmostEqual(cal.correct(170), -175)
        cal.apply('-15')
        self.assertAlmostEqual(cal.correct(-170), 175)

    def test_invalid_is_atomic(self):
        cal = HeadingCalibration(7)
        for invalid in ('abc', 'nan', 'inf', '-181', '181', ''):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                cal.apply(invalid)
            self.assertEqual(cal.offset_deg, 7)

    def test_manual_heading_reset_on_change(self):
        c = ManualController()
        c.set_enabled(True)
        c.set_measured_yaw(22, now=10)
        c.hold_reference = 22
        c.invalidate_yaw()
        c.set_measured_yaw(29, now=11)
        self.assertIsNone(c.hold_reference)
        self.assertEqual(c._yaw_rate_dps, 0)

    def test_realign_current_wp_keeps_index_and_resets_stable_timer(self):
        w = WPController(WPGains())
        now = time.monotonic()
        origin=(35.11,129.04)
        p1=move_ne(origin,12,0)
        p2=move_ne(origin,24,0)
        old=NavSample(*origin,50,True,now,0.0)
        w.start([p1,p2],old,now=now)
        # Simulate arrival to WP2 (but not mission finish).
        w.index = 1
        w._turn_stable_since=now-2.4
        w._yaw_rate=12
        w._phase='follow'
        nxt=NavSample(*p1,55,True,now+0.01,0.0)
        w.realign_current_waypoint(nxt,now=now+0.01)
        self.assertEqual(w.index,1)
        self.assertEqual(w.phase,'align')
        self.assertIsNone(w._turn_stable_since)
        self.assertEqual(w._yaw_rate,0)
        self.assertIsNone(w._last_fix)
        self.assertFalse(w.awaiting_choice)

    def test_realign_invalid_fix_does_not_arm(self):
        w=WPController()
        now=time.monotonic()
        pos=(35.11,129.04)
        w.start([move_ne(pos,15,0)],NavSample(*pos,0,True,now,0),now=now)
        with self.assertRaises(ValueError):
            w.realign_current_waypoint(NavSample(*pos,float('nan'),True,now,0),now=now)


@unittest.skipUnless(sys.platform=='win32' or os.environ.get('DISPLAY'),'Tk display is required')
class AppOffsetIntegration(unittest.TestCase):
    def setUp(self):
        import tkinter as tk
        from app import OperatorApp
        self.root=tk.Tk()
        self.app=OperatorApp(self.root)
        self.root.update()

    def tearDown(self):
        self.app._exit()
        self.root.update()

    def _feed(self):
        # lightweight fake B1 sample; original object stays unmodified.
        sample=Mock(latitude=35.1133,longitude=129.0463,speed=0.0,
                    yaw=-29.324,pitch=.55,roll=-.12,satellites=ord('A'))
        self.app.latest_telemetry=sample
        self.app.last_telemetry_at=time.monotonic()
        self.app.controller.set_measured_yaw(sample.yaw)
        return sample

    def test_corrected_ui_controller_wp_but_raw_unmodified(self):
        sample=self._feed()
        a=self.app
        a.heading_offset_input.set('+10.5')
        self.assertTrue(a._apply_heading_offset())
        self.assertAlmostEqual(sample.yaw,-29.324)
        self.assertAlmostEqual(a.controller.measured_yaw,-18.824)
        self.assertAlmostEqual(a._wp_sample().yaw,-18.824)
        self.assertEqual(a.telemetry_vars['yaw'].get(),'-18.824')
        self.assertIn('원본 -29.324',a.heading_offset_info.get())
        self.assertEqual(a.heading_calibration.offset_deg,10.5)

    def test_bad_input_does_not_change_current_offset(self):
        self._feed()
        a=self.app
        a.heading_offset_input.set('8')
        self.assertTrue(a._apply_heading_offset())
        a.heading_offset_input.set('181')
        from unittest.mock import patch
        with patch('app.messagebox.showwarning'):
            self.assertFalse(a._apply_heading_offset())
        self.assertEqual(a.heading_calibration.offset_deg,8)

    def test_active_wp_realign_before_next_step(self):
        a=self.app
        sample=self._feed()
        a._connected=True
        # HYPACK/client unaffected; local map and WP controller work.
        a.precise_position=Mock(latitude=sample.latitude,longitude=sample.longitude,valid=ord('A'))
        a.last_precise_at=time.monotonic()
        a.wp.start([move_ne((sample.latitude,sample.longitude),12,0)], a._wp_sample())
        a.wp._turn_stable_since=time.monotonic()-2.0
        a.heading_offset_input.set('-6')
        from unittest.mock import patch
        with patch.object(a.transport, 'publish') as publish:
            self.assertTrue(a._apply_heading_offset())
            self.assertTrue(publish.called)
            self.assertEqual(len(publish.call_args.args[0]), 47)
        self.assertTrue(a.wp.active)
        self.assertIn(a.wp.phase,('brake','align'))
        self.assertIsNone(a.wp._turn_stable_since)
        self.assertAlmostEqual(a._wp_sample().yaw, -35.324)

    def test_gui_entry_and_button_exist(self):
        self.assertTrue(self.app.heading_offset_entry.winfo_exists())
        self.assertEqual(self.app._buttons['heading_apply'].cget('text'), '보정 적용')
        self.assertIn('v3.5.3.2', self.root.title())

if __name__=='__main__':unittest.main()
