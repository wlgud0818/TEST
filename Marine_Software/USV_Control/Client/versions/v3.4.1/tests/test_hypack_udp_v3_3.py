"""v3.3: HYPACK UDP loopback fanout, exact bytes, no HDT navigation parsing."""
import os
import socket
import sys
import threading
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, os.path.dirname(os.path.dirname(__file__)))
from hypack_udp import NMEAUdpForwarder
from hardware import SerialHub
from service import Receiver
from sensors import Navigation, update_nav


class StreamPort:
    def __init__(self, parts):
        self.parts = list(parts)
        self.is_open = True

    def readline(self):
        if self.parts:
            return self.parts.pop(0)
        time.sleep(0.005)
        return b''

    def close(self):
        self.is_open = False


class TestNmeaUdp(unittest.TestCase):
    def setUp(self):
        self.listener = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.listener.bind(('127.0.0.1', 0))
        self.listener.settimeout(.25)
        self.port = self.listener.getsockname()[1]

    def tearDown(self):
        self.listener.close()

    def test_exact_rmc_and_hdt_bytes_with_checksum(self):
        relay = NMEAUdpForwarder(port=self.port)
        try:
            for line in (b'$GPRMC,123519,A,4807.038,N,01131.000,E,0.1,0.0,230394,,*1D\r\n',
                         b'$GPHDT,157.3,T*38\r\n', b'$VNINS,1,2,3,157.3,0,0*00\n'):
                self.assertTrue(relay.forward(line))
                recv, peer = self.listener.recvfrom(2048)
                self.assertEqual(recv, line)
                self.assertEqual(peer[0], '127.0.0.1')
            self.assertEqual(relay.status()['packets_sent'], 3)
        finally:
            relay.close()

    def test_no_hdt_client_parsing(self):
        nav = Navigation()
        self.assertFalse(update_nav(nav, '$GPHDT,157.3,T*38'))
        self.assertFalse(nav.has_ins)
        self.assertEqual(nav.yaw, 0)

    def test_disabled_sender_and_bad_fragments(self):
        relay = NMEAUdpForwarder(port=self.port, enabled=False)
        try:
            self.assertFalse(relay.forward(b'$GPRMC,...*00\r\n'))
            relay.set_enabled(True)
            for malformed in (b'$GPHDT,1.0,T*11', b'\x00\x01\n', b'',
                              b'$' + b'A'*2000 + b'\r\n'):
                self.assertFalse(relay.forward(malformed))
            self.assertEqual(relay.status()['packets_sent'], 0)
            self.listener.settimeout(.05)
            with self.assertRaises(socket.timeout):
                self.listener.recvfrom(2048)
        finally:
            relay.close()

    def test_udp_send_error_does_not_crash_navigation(self):
        sender = NMEAUdpForwarder(host='256.0.0.0', port=50000)
        try:
            self.assertFalse(sender.forward(b'$GPHDT,3.0,T*00\r\n'))
            self.assertEqual(sender.status()['send_errors'], 1)
        finally:
            sender.close()

    def test_simulated_com5_partial_readline_reassembly_and_independent_parse(self):
        receiver = Receiver('127.0.0.1', 0, hypack_udp_port=self.port)
        port = StreamPort([
            b'$GPRMC,000001,A,3504.000,N,12905.000,E,2.4,0.0*00\r',
            b'\n$GPHDT,105.5,T*17\r\n',
            b'$VNINS,1,2,3,94,1,2*3A\r\n',
        ])
        receiver.hub.ports['gnss'] = port
        thread = threading.Thread(target=receiver.hub._read_gnss,
                                  args=(port, threading.Event(), 'ins'), daemon=True)
        thread.start()
        try:
            expected = (b'$GPRMC,000001,A,3504.000,N,12905.000,E,2.4,0.0*00\r\n',
                        b'$GPHDT,105.5,T*17\r\n',
                        b'$VNINS,1,2,3,94,1,2*3A\r\n')
            for sample in expected:
                self.assertEqual(self.listener.recvfrom(2048)[0], sample)
            # UDP forwarding can finish before the reader thread updates the
            # navigation snapshot; wait briefly for independent parsing.
            deadline = time.monotonic() + 0.5
            while receiver.snapshot.nav.yaw != 94. and time.monotonic() < deadline:
                time.sleep(0.005)
            self.assertEqual(receiver.snapshot.nav.yaw, 94.)
            self.assertAlmostEqual(receiver.snapshot.nav.latitude, 35+4/60)
            self.assertEqual(receiver.hypack_udp.status()['packets_sent'], 3)
            self.assertEqual(len(receiver.telemetry()), 55)
        finally:
            receiver.hub.stop.set()
            thread.join(timeout=1.)
            receiver.hypack_udp.close()

    def test_gps_mode_does_not_forward_to_hypack(self):
        receiver = Receiver(hypack_udp_port=self.port, gnss_mode='gps')
        port = StreamPort([b'$GPRMC,000001,A,3504.000,N,12905.000,E,2.4\r\n'])
        receiver.hub.ports['gnss'] = port
        stop = threading.Event()
        thread = threading.Thread(target=receiver.hub._read_gnss,
                                  args=(port, stop, 'gps'), daemon=True)
        thread.start()
        time.sleep(.04)
        stop.set(); thread.join(timeout=1.)
        try:
            self.assertEqual(receiver.snapshot.nav.valid, ord('A'))
            self.assertEqual(receiver.hypack_udp.status()['packets_sent'], 0)
            self.listener.settimeout(.05)
            with self.assertRaises(socket.timeout):
                self.listener.recvfrom(2048)
        finally:
            receiver.hypack_udp.close()

    def test_external_hypack_not_running_still_sends_without_blocking(self):
        unused_port = self.port + 1 if self.port < 65535 else self.port - 1
        forwarder = NMEAUdpForwarder(port=unused_port)
        try:
            start = time.monotonic()
            for _ in range(500):
                self.assertTrue(forwarder.forward(b'$GPHDT,15.0,T*00\r\n'))
            self.assertLess(time.monotonic()-start, 1.0)
        finally:
            forwarder.close()

    def test_no_extra_com_port_created(self):
        from hardware import GNSS_PROFILES
        self.assertEqual(GNSS_PROFILES['ins'], ('COM5', 115200))
        self.assertNotIn('HYPACK', GNSS_PROFILES)
        self.assertEqual(NMEAUdpForwarder().destination, ('127.0.0.1',50000))


if __name__ == '__main__':
    unittest.main()
