import math
import struct
import time
import unittest
from hardware import mix, NEUTRAL
from service import Receiver
from protocol import encode_status

class StubHub:
    def __init__(self): self.writes=[]
    def write(self,target,command,required=False):
        self.writes.append((target,command)); return True

class DiagonalAllocatorTest(unittest.TestCase):
    def test_all_diagonals(self):
        cases=[((2000,-500,0), (34267,34267,34767,34767)),
               ((2000,500,0),  (34767,34767,34267,34267)),
               ((-2000,-500,0),(30767,30767,31267,31267)),
               ((-2000,500,0),(31267,31267,30767,30767))]
        for args,expected in cases:
            with self.subTest(args=args):
                self.assertEqual(mix(*args,2000),expected)
                d=[v-NEUTRAL for v in expected]
                self.assertEqual(d[0]+d[2],d[1]+d[3])

    def test_wq_we_unchanged(self):
        self.assertEqual(mix(2000,0,-500,2000),(34267,34767,34767,34767))
        self.assertEqual(mix(2000,0,+500,2000),(34767,34767,34767,34267))

    def test_heading_hold_adjusts_single_bow_after_diagonal(self):
        values=mix(2000,-500,-100,2000)
        self.assertEqual(values,(34167,34267,34767,34767))

    def test_no_ins_uses_nan_yaw_without_changing_wire_length(self):
        r=Receiver('127.0.0.1',0,hub=StubHub(),gnss_mode='none')
        f=r.telemetry(); self.assertEqual(len(f),55)
        self.assertTrue(math.isnan(struct.unpack_from('>f',f,16)[0]))
        r.gnss_mode='ins'
        r._gnss('$VNINS,0,0,0,38,0,0')
        f=r.telemetry()
        self.assertAlmostEqual(struct.unpack_from('>f',f,16)[0],38)
        r.last_ins_at=time.monotonic()-10
        self.assertTrue(math.isnan(struct.unpack_from('>f',r.telemetry(),16)[0]))

if __name__ == '__main__': unittest.main()
