import unittest, struct, time
from protocol import encode_precise_position, STATE_LEN, PRECISION_LEN, encode_status
from service import Receiver
from hardware import SerialHub

class PreciseB2(unittest.TestCase):
    def test_wire_double_precision_without_changing_b1(self):
        lat,lon=35.1132889123,129.0462189234
        frame=encode_precise_position(lat,lon,.5,ord('A'))
        self.assertEqual(len(frame),PRECISION_LEN)
        self.assertEqual(frame[:4],b'\xff\xff\x7e\xb2')
        self.assertEqual(struct.unpack_from('>d',frame,12)[0],lon)
        self.assertEqual(len(encode_status(lat,lon)),STATE_LEN)
    def test_only_fresh_rmc_ins_mode_sends_precision(self):
        r=Receiver(host='127.0.0.1',port=0,gnss_mode='ins')
        with r.lock:
            r.snapshot.nav.latitude=35.1132889123
            r.snapshot.nav.longitude=129.0462189234
            r.snapshot.nav.speed=.5
            r.snapshot.nav.has_rmc=True
            r.snapshot.nav.valid=ord('A')
        r.last_rmc_at=time.monotonic()
        self.assertEqual(len(r.precise_telemetry()),30)
        r.last_rmc_at-=5
        self.assertEqual(r.precise_telemetry(),b'')
        r.gnss_mode='none';r.last_rmc_at=time.monotonic()
        self.assertEqual(r.precise_telemetry(),b'')
        r.hypack_udp.close()

if __name__=='__main__':unittest.main()
