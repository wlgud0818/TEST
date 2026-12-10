import unittest
import time
from dataclasses import replace
from unittest.mock import MagicMock
from protocol import parse_command
from service import Receiver, CAN_TX_PERIOD
from hardware import MotorState,NEUTRAL
from sensors import Navigation

class WPPacketTest(unittest.TestCase):
    def test_marker_parsing_does_not_affect_manual(self):
        import struct
        data=bytearray(b'\xff\xff\x7e\x01'+struct.pack('>iii',100,200,-50)+struct.pack('>f',0.)+b'\x02\x01\x01'+struct.pack('>ii',2000,1)+b'\x00'*11+b'\xff\xff\xfe\r\n')
        cmd=parse_command(data)
        self.assertTrue(cmd.wp_active)
        self.assertEqual((cmd.surge,cmd.sway,cmd.yaw_rate),(100,200,-50))
        self.assertEqual(len(data),47)
        data[20]=0
        self.assertFalse(parse_command(bytes(data)).wp_active)

    def test_wp_requires_fresh_real_gnss_and_ins(self):
        hub=MagicMock()
        hub.write.return_value=True
        r=Receiver(hub=hub,gnss_mode='ins')
        from protocol import Command
        cmd=Command(mode=1,surge=1000,limit=2000,wp_active=True)
        r.apply(cmd)
        self.assertEqual(r.snapshot.thrust,(NEUTRAL,)*4)
        self.assertFalse(r.snapshot.wp_active)
        r.snapshot.nav=Navigation(latitude=35.0,longitude=129.0,yaw=90,
                                  valid=ord('A'),has_rmc=True,has_ins=True)
        r.last_ins_at=r.last_rmc_at=time.monotonic()
        r._last_motor_attempt_at -= CAN_TX_PERIOD
        r.apply(cmd)
        self.assertTrue(r.snapshot.wp_active)
        self.assertNotEqual(r.snapshot.thrust,(NEUTRAL,)*4)
        r.last_ins_at=time.monotonic()-3
        r.apply(cmd)
        self.assertEqual(r.snapshot.thrust,(NEUTRAL,)*4)
        self.assertFalse(r.snapshot.wp_active)

    def test_wp_non_ins_mode_disallowed_manual_kept(self):
        hub=MagicMock();hub.write.return_value=True
        from protocol import Command
        r=Receiver(hub=hub,gnss_mode='none')
        r.apply(Command(mode=1,surge=800,limit=2000,wp_active=True))
        self.assertEqual(r.snapshot.thrust,(NEUTRAL,)*4)
        r._last_motor_attempt_at -= CAN_TX_PERIOD
        r.apply(Command(mode=1,surge=800,limit=2000))
        self.assertNotEqual(r.snapshot.thrust,(NEUTRAL,)*4)
        self.assertFalse(r.snapshot.wp_active)

if __name__=='__main__':unittest.main()
