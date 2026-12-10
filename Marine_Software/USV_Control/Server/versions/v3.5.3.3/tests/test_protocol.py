import random
import struct
import unittest

from protocol import (HEADER, TRAILER, COMMAND_SIZE, TELEMETRY_SIZE,
                      TelemetryParser, decode_telemetry, manual_packet, stop_packet)


class WireFormatTests(unittest.TestCase):
    def test_manual_exact_byte_offsets(self):
        packet = manual_packet(2000, -1050, 500, 2000, 25, relay=True, esc=False)
        self.assertEqual(len(packet), 47)
        self.assertEqual(packet[:4], b'\xff\xff\x7e\x01')
        self.assertEqual(struct.unpack('>iii', packet[4:16]), (2000, -1050, 500))
        self.assertEqual(packet[16:21], b'\x00' * 5)  # target-head disabled, spare
        self.assertEqual(packet[21], 1)
        self.assertEqual(packet[22], 0)
        self.assertEqual(struct.unpack('>ii', packet[23:31]), (2000, 25))
        self.assertEqual(packet[31:42], b'\x00' * 11)
        self.assertEqual(packet[42:], TRAILER)

    def test_stop_exact_match(self):
        self.assertEqual(stop_packet(), HEADER + b'\x00' * 39 + TRAILER)
        self.assertEqual(len(stop_packet()), COMMAND_SIZE)

    def test_manual_neutral_still_has_relay_esc(self):
        p = manual_packet(0, 0, 0, 2000, 1, True, True)
        self.assertEqual(p[21:23], b'\x01\x01')

    def test_int32_boundary(self):
        manual_packet(2**31-1, -(2**31), 0, 1, 1)
        with self.assertRaises(ValueError):
            manual_packet(2**31, 0, 0, 1, 1)

    @staticmethod
    def frame(lat=35.0, yaw=90.0):
        frame = (HEADER + b'\xb1' + struct.pack('>11f',
                lat, 129.1234, 3.5, yaw, -2.0, 1.5, 200.0, 24.3, 7.6, 31.0, 1.8) +
                bytes([12, 2]) + TRAILER)
        assert len(frame) == TELEMETRY_SIZE
        return frame

    def test_decode_55_bytes(self):
        t = decode_telemetry(self.frame())
        self.assertAlmostEqual(t.latitude, 35.0)
        self.assertAlmostEqual(t.longitude, 129.1234, places=3)
        self.assertAlmostEqual(t.yaw, 90.0)
        self.assertAlmostEqual(t.thruster_rpm, 200.0)
        self.assertEqual(t.satellites, 12)
        self.assertEqual(t.current_wp, 2)

    def test_tcp_fragment_and_coalesced_stream(self):
        frames = [self.frame(30 + i, 20 + i) for i in range(15)]
        stream = b'garbage\xff\xff' + b''.join(frames[:5]) + b'noise' + b''.join(frames[5:])
        parser = TelemetryParser()
        rng = random.Random(100)
        output = []
        i = 0
        while i < len(stream):
            n = rng.randint(1, 45)
            output.extend(parser.feed(stream[i:i+n]))
            i += n
        self.assertEqual(len(output), len(frames))
        self.assertEqual([round(t.latitude) for t in output], list(range(30, 45)))

    def test_invalid_frame_recovery(self):
        parser = TelemetryParser()
        corrupt = bytearray(self.frame())
        corrupt[-1] = 5
        out = parser.feed(bytes(corrupt) + self.frame(45.0))
        self.assertEqual(len(out), 1)
        self.assertAlmostEqual(out[0].latitude, 45.0)

    def test_split_header_boundary(self):
        parser = TelemetryParser()
        frame = self.frame()
        self.assertEqual(parser.feed(frame[:2]), [])
        self.assertEqual(parser.feed(frame[2:35]), [])
        self.assertEqual(len(parser.feed(frame[35:])), 1)


if __name__ == '__main__':
    unittest.main()
