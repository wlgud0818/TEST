import threading
import time
import unittest
from unittest.mock import patch
from can_tx_guard import validated_frames, CAN_FRAME_GAP
from can_diagnostics import Meter
from hardware import SerialHub, thruster_frames, esc_frames, NEUTRAL
from service import Receiver
from protocol import Command

N = (NEUTRAL,)*4
M = (NEUTRAL+1000,)*4

class Port:
    is_open = True
    def __init__(self):
        self.writes = []
        self.first = threading.Event()
        self.fail_at = None
    def write(self, b):
        self.writes.append((time.monotonic(), b))
        self.first.set()
        return len(b)-1 if len(self.writes)==self.fail_at else len(b)
    def close(self): self.is_open=False

class PacingTests(unittest.TestCase):
    def setUp(self):
        self.h = SerialHub(gnss_mode='none')
        self.p = Port(); self.h.ports['motor'] = self.p
        self.m = Meter()
        self.h.can_diagnostics = type('D', (), {'meter': self.m, 'close':lambda self:None})()
        self.addCleanup(self.h.close)
    def wait_idle(self):
        end=time.monotonic()+2
        while self.h._tx_busy and time.monotonic()<end: time.sleep(.005)
        self.assertFalse(self.h._tx_busy)
    def assert_gaps(self):
        for a,b in zip(self.p.writes,self.p.writes[1:]):
            self.assertGreaterEqual(b[0]-a[0], CAN_FRAME_GAP-.0005)
    def test_paced_group_and_esc_global_gap(self):
        self.assertTrue(self.h.write('motor',thruster_frames(M)))
        self.assertTrue(self.h.write('motor',esc_frames(False)))
        self.assertEqual(b''.join(b for _,b in self.p.writes),thruster_frames(M)+esc_frames(False))
        self.assert_gaps()
    def test_normal_submit_nonblocking_no_queue(self):
        done=threading.Event(); start=time.monotonic()
        self.assertTrue(self.h.submit_motor(thruster_frames(M),done.set))
        self.assertLess(time.monotonic()-start,.1)
        self.assertFalse(self.h.submit_motor(thruster_frames(N),lambda:None))
        self.assertTrue(done.wait(2)); self.wait_idle()
        self.assertEqual(len(self.p.writes),4); self.assert_gaps()
    def test_stop_cancels_remaining_non_neutral(self):
        done=threading.Event()
        self.assertTrue(self.h.submit_motor(thruster_frames(M),done.set))
        self.assertTrue(self.p.first.wait(1))
        self.assertTrue(self.h.write('motor',thruster_frames(N)))
        self.wait_idle()
        self.assertFalse(done.is_set())
        self.assertEqual([b for _,b in self.p.writes][-4:],list(validated_frames(thruster_frames(N))))
        self.assertLess(len(self.p.writes),8); self.assert_gaps()
        self.assertEqual(self.m.count['tx_cancelled_groups'],1)
    def test_partial_write_latches_and_no_followup(self):
        self.p.fail_at=2
        self.assertFalse(self.h.write('motor',thruster_frames(M)))
        self.assertEqual(len(self.p.writes),2)
        self.assertFalse(self.h.write('motor',thruster_frames(N)))
        self.assertFalse(self.h.submit_motor(thruster_frames(M),lambda:None))
        self.assertEqual(len(self.p.writes),2)
        self.assertEqual(self.m.count['tx_boundary_faults'],1)
        self.assertEqual(self.m.count['tx_frames'],1)
    def test_invalid_group_is_rejected_before_first_write(self):
        data=thruster_frames(M)
        for bad in (data[:-1],data.replace(b'00656',b'00657',1),data.replace(b'e0006',b'e0005',1),data.replace(b'00000000',b'00000001',1),data.replace(b'83e7',b'ffff',1),b'check',esc_frames(True).replace(b'101',b'102',1)):
            self.assertFalse(self.h.write('motor',bad))
        self.assertEqual(self.p.writes,[])
        self.assertEqual(self.m.count['tx_validation_rejects'],7)
    def test_valid_mixer_range(self):
        for v in (0,1,NEUTRAL,65534): self.assertEqual(len(validated_frames(thruster_frames((v,)*4))),4)
        with self.assertRaises(ValueError): validated_frames(thruster_frames((65535,)*4))
    def test_real_receiver_frequent_input_and_stop(self):
        r=Receiver(hub=self.h,gnss_mode='none'); self.addCleanup(r.hypack_udp.close)
        start=time.monotonic(); n=0
        while time.monotonic()-start<1.65:
            r.apply(Command(mode=1,surge=1000+n%100,sway=200 if n%2 else -200,limit=3600));n+=1;time.sleep(.01)
        self.wait_idle()
        self.assertGreater(n,100)
        self.assertIn(len(self.p.writes),(16,20))
        r.apply(Command(mode=0))
        self.assertEqual(r.snapshot.thrust,N)
        self.assertEqual([b for _,b in self.p.writes][-4:],list(validated_frames(thruster_frames(N))))
        self.assert_gaps()
    def test_shutdown_no_late_motion(self):
        r=Receiver(hub=self.h,gnss_mode='none'); self.addCleanup(r.hypack_udp.close)
        r.apply(Command(mode=1,surge=1000,limit=3600));self.assertTrue(self.p.first.wait(1));r.close()
        self.assertEqual([b for _,b in self.p.writes][-4:],list(validated_frames(thruster_frames(N))))
        self.assertFalse(self.h._tx_busy)
        self.assert_gaps()

    def test_virtual_60min_paced_duplex(self):
        # Real SerialHub paced write path, with virtual clock and simulated RX.
        class Clock:
            def __init__(self): self.t=0.; self.next_rx=0.
            def __call__(self): return self.t
            def advance(self, target):
                while self.next_rx < target and self.next_rx < 3600:
                    self.t=max(self.t,self.next_rx)
                    m.rx(rx);self.next_rx+=1.
                self.t=max(self.t,target)
            def sleep(self, delay): self.advance(self.t+delay+1e-9)
        c=Clock();m=Meter(c)
        rx=b''.join(f'e000{n}006{k}8'.encode()+b'00'*8+b'\r' for n in range(5,9) for k in (6,7))
        self.h.can_diagnostics=type('D',(),{'meter':m,'close':lambda self:None})()
        with patch('hardware.time.monotonic',c),patch('hardware.time.sleep',c.sleep):
            for i in range(9000):
                c.advance(i*.4)
                v=NEUTRAL+1+i%3000
                self.assertTrue(self.h.write('motor',thruster_frames((v,)*4)))
            c.advance(3600)
            row,_=m.snapshot()
        self.assertEqual(row['tx_frames_total'],36000)
        self.assertEqual(row['rx_frames_total'],28800)
        self.assertEqual(row['combined_fps'],18)
        self.assertGreaterEqual(row['tx_host_min_gap_ms'],50)
        self.assertLessEqual(row['peak_100ms_frames_session'],10)
        self.assertEqual(row['tx_boundary_faults_total'],0)
        self.assertEqual(row['tx_validation_rejects_total'],0)

if __name__=='__main__':unittest.main()
