"""v3.4.3 minimal UI patch and focus-loss regressions."""
import os
import sys
import unittest
from pathlib import Path
from unittest.mock import MagicMock
from PIL import Image
from control import ManualController, Settings

class TransparentLogoTests(unittest.TestCase):
    def test_header_and_connection_images_have_alpha(self):
        base=Path(__file__).resolve().parents[1]/'assets'
        for name in ('kiost_header.png','kiost_connection.png'):
            with self.subTest(name=name):
                im=Image.open(base/name)
                self.assertEqual(im.mode,'RGBA')
                self.assertEqual(im.getpixel((0,0))[3],0)

class KeyboardFocusTests(unittest.TestCase):
    def test_focus_loss_preserves_manual_relay_esc_but_zeros_thrust(self):
        from app import OperatorApp
        ctl=ManualController(Settings(speed_gain=100, speed_limit=2000))
        ctl.set_enabled(True)
        ctl.relay=True;ctl.esc=True
        ctl.key_down('W');ctl.step(now=1.0)
        self.assertNotEqual(ctl.surge,0)
        app=OperatorApp.__new__(OperatorApp)
        app.controller=ctl
        app.transport=MagicMock()
        app._update_widgets=MagicMock();app._log=MagicMock()
        app._pause_motion_on_focus_loss()
        self.assertTrue(ctl.enabled)
        self.assertTrue(ctl.relay)
        self.assertTrue(ctl.esc)
        self.assertEqual((ctl.surge,ctl.sway,ctl.heading),(0,0,0))
        self.assertEqual(ctl.pressed,set())
        app.transport.publish.assert_called_once()
        self.assertTrue(app.transport.publish.call_args.kwargs['immediate'])
        # Sender packet retains relay and esc flags even with zero axes.
        from protocol import HEADER, MANUAL_COMMAND
        import struct
        p=app.transport.publish.call_args.args[0]
        self.assertTrue(p.startswith(HEADER + bytes([MANUAL_COMMAND])))
        self.assertEqual(struct.unpack('>iii',p[4:16]), (0,0,0))
        self.assertEqual(p[21],1)
        self.assertEqual(p[22],1)

    def test_no_spurious_packet_if_already_neutral(self):
        from app import OperatorApp
        ctl=ManualController()
        ctl.set_enabled(True);ctl.relay=True;ctl.esc=True
        app=OperatorApp.__new__(OperatorApp)
        app.controller=ctl;app.transport=MagicMock()
        app._update_widgets=MagicMock();app._log=MagicMock()
        app._pause_motion_on_focus_loss()
        app.transport.publish.assert_not_called()
        self.assertTrue(ctl.enabled and ctl.relay and ctl.esc)

    def test_manual_disarmed_on_explicit_stop_unchanged(self):
        ctl=ManualController();ctl.set_enabled(True);ctl.relay=True;ctl.esc=True
        ctl.emergency_stop()
        self.assertFalse(ctl.enabled)

if __name__=='__main__':unittest.main()
