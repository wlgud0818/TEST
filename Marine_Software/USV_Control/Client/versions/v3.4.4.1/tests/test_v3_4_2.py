"""New version retains 47B/55B protocol and WP/manual interlock."""
import unittest
import time
from unittest.mock import MagicMock
from hardware import NEUTRAL
from service import Receiver, CAN_TX_PERIOD
from sensors import Navigation
from protocol import Command, encode_status, parse_command

class Compatibility(unittest.TestCase):
    def test_new_version_and_existing_protocol(self):
        from pathlib import Path
        title_source=(Path(__file__).resolve().parents[1]/'app.py').read_text(encoding='utf8')
        self.assertIn("NAVIGATION MANUAL RECEIVER v3.4.4",title_source)
        packet=encode_status(35.,129.,1.,0.,0.,0.)
        self.assertEqual(len(packet),55)

    def test_new_manual_command_after_wp_is_normal(self):
        hub=MagicMock();hub.write.return_value=True
        r=Receiver(hub=hub,gnss_mode='ins')
        r.snapshot.nav=Navigation(latitude=35.0,longitude=129.0,yaw=90.,valid=ord('A'),has_rmc=True,has_ins=True)
        r.last_ins_at=r.last_rmc_at=time.monotonic()
        r.apply(Command(mode=1,surge=1000,limit=2000,wp_active=True))
        self.assertTrue(r.snapshot.wp_active)
        r.apply(Command(mode=1,surge=0,sway=0,yaw_rate=0,limit=2000,wp_active=False))
        self.assertFalse(r.snapshot.wp_active)
        self.assertEqual(r.snapshot.thrust,(NEUTRAL,)*4)
        r._last_motor_attempt_at -= CAN_TX_PERIOD
        r.apply(Command(mode=1,surge=500,limit=2000,wp_active=True))
        self.assertTrue(r.snapshot.wp_active)
        self.assertNotEqual(r.snapshot.thrust,(NEUTRAL,)*4)

if __name__=='__main__': unittest.main()
