"""Regression tests: GNSS is optional and fully independent of motor/TCP."""
import os
import sys
import struct
import time
import unittest
from unittest.mock import patch
sys.path.insert(0, os.path.dirname(os.path.dirname(__file__)))

from sensors import Navigation, update_nav, is_rmc
from hardware import GNSS_PROFILES, SerialHub, NEUTRAL, mix, thruster_frames
from service import Receiver
from protocol import HEAD, TAIL, parse_command


class FakePort:
    def __init__(self, name, baud):
        self.name, self.baudrate = name, baud
        self.is_open = True
        self.in_waiting = 0
        self.writes = []
        self.dtr = False

    def readline(self):
        time.sleep(.005)
        return b''

    def read(self, size):
        time.sleep(.005)
        return b''

    def write(self, value):
        self.writes.append(value)
        return len(value)

    def close(self):
        self.is_open = False


class FakeHardware:
    def __init__(self):
        self.writes = []
        self.gnss_mode = 'ins'
        self.gnss_status = '테스트'
        self.switches = []

    def open(self): pass
    def close(self): pass
    def write(self, target, command, required=False):
        self.writes.append((target, command))
        return True
    def set_gnss_mode(self, mode):
        self.switches.append(mode)
        self.gnss_mode = mode
        self.gnss_status = '미사용 (정상)' if mode == 'none' else '테스트 수신 대기'
        return mode != 'gps'  # Deliberately simulate missing COM10


class TestNmeaRmc(unittest.TestCase):
    def test_talker_ids(self):
        for name in ('$GPRMC', '$GNRMC', '$GARMC', '$GLRMC', '$BDRMC'):
            with self.subTest(name=name):
                self.assertTrue(is_rmc(name + ',123,A,3504.0,N,12905.0,E,1.2'))
        self.assertFalse(is_rmc('$GPGGA,...'))
        self.assertFalse(is_rmc('$GPVTG,...'))
        self.assertFalse(is_rmc('$VNINS,....'))

    def test_rmc_mixed_nmea_stream(self):
        nav = Navigation()
        messages = [
            '$GPGGA,000001,3504.000,N,12905.000,E,1,04,1.0,0.0,M',
            '$GPGSA,A,3,05,01,02',
            '$GPVTG,123.4,T,,M,2.4,N',
            '$GPRMC,000001,A,3504.000,N,12905.000,E,2.4,0.0,010101',
            '$GPGLL,3504.000,N,12905.000,E,000001,A',
        ]
        self.assertEqual([update_nav(nav, line, allow_ins=False) for line in messages],
                         [False, False, False, True, False])
        self.assertEqual(nav.valid, ord('A'))
        self.assertAlmostEqual(nav.latitude, 35 + 4/60)
        self.assertAlmostEqual(nav.longitude, 129 + 5/60)
        self.assertFalse(nav.has_ins)

    def test_vnins_disabled_for_gps(self):
        nav = Navigation()
        self.assertFalse(update_nav(nav, '$VNINS,1,2,3,45,1,2', allow_ins=False))
        self.assertEqual(nav.yaw, 0)
        self.assertFalse(nav.has_ins)

    def test_malformed_coordinates_do_not_corrupt_fix(self):
        nav = Navigation(latitude=35.0, longitude=129.0, valid=ord('A'))
        self.assertFalse(update_nav(nav, '$GPRMC,000001,A,XYZ,N,12905.000,E,2.4'))
        self.assertEqual((nav.latitude, nav.longitude, nav.valid), (35., 129., ord('A')))

    def test_no_fix_status(self):
        nav = Navigation()
        self.assertTrue(update_nav(nav, '$GPRMC,000001,V,,,,,0.0'))
        self.assertEqual(nav.valid, ord('V'))
        self.assertFalse(nav.has_ins)


class TestOptionalGnss(unittest.TestCase):
    def test_profiles_exact(self):
        self.assertEqual(GNSS_PROFILES['ins'], ('COM5', 115200))
        self.assertEqual(GNSS_PROFILES['gps'], ('COM10', 4800))
        self.assertEqual(GNSS_PROFILES['none'], (None, None))

    def test_none_does_not_open_serial(self):
        hub = SerialHub(gnss_mode='none')
        created = []
        def opener(name, baud, **kwargs):
            created.append((name, baud))
            return FakePort(name, baud)
        with patch.dict(sys.modules, {'serial': object()}):
            with patch.object(hub, '_open_serial', side_effect=opener):
                hub.open()
                try:
                    self.assertNotIn('gnss', hub.ports)
                    self.assertEqual(created, [('COM3',115200), ('COM4',9600),('COM8',9600)])
                    self.assertEqual(hub.gnss_status, '미사용 (정상)')
                finally: hub.close()

    def test_switch_only_gnss_and_baud(self):
        hub = SerialHub(gnss_mode='ins')
        created = []
        def opener(name, baud, **kwargs):
            port = FakePort(name, baud)
            created.append(port)
            return port
        with patch.dict(sys.modules, {'serial': object()}):
            with patch.object(hub, '_open_serial', side_effect=opener):
                hub.open()
                try:
                    self.assertEqual(hub.ports['gnss'].name, 'COM5')
                    self.assertEqual(hub.ports['gnss'].baudrate, 115200)
                    motors = hub.ports['motor']
                    relays = hub.ports['relay']
                    winches = hub.ports['winch']
                    ins_port = hub.ports['gnss']
                    self.assertTrue(hub.set_gnss_mode('gps'))
                    self.assertFalse(ins_port.is_open)
                    self.assertEqual(hub.ports['gnss'].name, 'COM10')
                    self.assertEqual(hub.ports['gnss'].baudrate, 4800)
                    self.assertIs(hub.ports['motor'], motors)
                    self.assertIs(hub.ports['relay'], relays)
                    self.assertIs(hub.ports['winch'], winches)
                    self.assertTrue(hub.set_gnss_mode('none'))
                    self.assertNotIn('gnss', hub.ports)
                    self.assertTrue(motors.is_open)
                finally: hub.close()

    def test_missing_gnss_does_not_block_motor(self):
        hub = SerialHub(gnss_mode='ins')
        def opener(name, baud, **kwargs):
            if name in ('COM5', 'COM10'):
                raise OSError('No port')
            return FakePort(name, baud)
        with patch.dict(sys.modules, {'serial': object()}):
            with patch.object(hub, '_open_serial', side_effect=opener):
                hub.open()
                try:
                    self.assertIn('motor', hub.ports)
                    self.assertNotIn('gnss', hub.ports)
                    self.assertEqual(hub.gnss_status, '포트 연결 실패')
                    self.assertTrue(hub.write('motor', thruster_frames((NEUTRAL,)*4), required=True))
                finally: hub.close()

    def test_no_gnss_reset_and_motor_command(self):
        hub = FakeHardware()
        srv = Receiver('127.0.0.1', 0, hub=hub)
        srv._gnss('$GPRMC,000001,A,3504.000,N,12905.000,E,2.4')
        srv._gnss('$VNINS,1,2,3,74,1,-2')
        self.assertEqual(srv.snapshot.nav.valid, ord('A'))
        self.assertTrue(srv.set_gnss_mode('none'))
        self.assertEqual(srv.snapshot.nav.latitude, 0)
        self.assertEqual(srv.snapshot.nav.yaw, 0)
        self.assertEqual(srv.snapshot.nav.valid, 0)
        srv._gnss('$GPRMC,000001,A,3504.000,N,12905.000,E,2.4')
        self.assertEqual(srv.snapshot.nav.valid, 0)
        self.assertEqual(srv.telemetry()[48], 0)
        # Motor commands and wire responses are still produced.
        frame = HEAD + b'\x01' + struct.pack('>iii', 2000,0,0) + struct.pack('>f',0.) + b'\0\0\0' + struct.pack('>ii',2000,1) + bytes(11) + TAIL
        cmd = parse_command(frame)
        srv.apply(cmd)
        self.assertEqual(hub.writes[-1], ('motor', thruster_frames((NEUTRAL+2000,)*4)))
        self.assertEqual(len(srv.telemetry()), 55)

    def test_missing_gps_com10_keeps_tcp(self):
        hub = FakeHardware()
        srv = Receiver('127.0.0.1', 0, hub=hub)
        self.assertFalse(srv.set_gnss_mode('gps'))
        srv._gnss('$VNINS,1,2,3,130,2,3')
        self.assertEqual(srv.snapshot.nav.yaw, 0)
        srv._gnss('$GPRMC,000001,A,3504.000,N,12905.000,E,2.4')
        self.assertEqual(srv.snapshot.nav.valid, ord('A'))
        self.assertEqual(len(srv.telemetry()), 55)

    def test_source_change_clears_stale_nav(self):
        hub = FakeHardware()
        srv = Receiver('127.0.0.1', 0, hub=hub)
        srv._gnss('$VNINS,1,2,3,94,1,2')
        self.assertTrue(srv.snapshot.nav.has_ins)
        self.assertFalse(srv.set_gnss_mode('gps'))
        self.assertFalse(srv.snapshot.nav.has_ins)
        self.assertEqual(srv.snapshot.nav.yaw, 0.)

    def test_invalid_profile(self):
        with self.assertRaises(ValueError):
            Receiver(gnss_mode='random')
        with self.assertRaises(ValueError):
            SerialHub(gnss_mode='COM11')


if __name__ == '__main__': unittest.main()
