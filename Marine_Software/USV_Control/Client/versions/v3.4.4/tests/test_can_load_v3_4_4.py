"""Deterministic command-count and stop-path tests; no physical CAN hardware."""
import unittest
from unittest.mock import patch
from protocol import Command
from service import Receiver, CAN_TX_PERIOD
from hardware import NEUTRAL, thruster_frames, esc_frames, MotorParser

N = (NEUTRAL,) * 4

class Clock:
    def __init__(self): self.now = 10.0
    def __call__(self): return self.now

class Hub:
    def __init__(self, clock):
        self.clock = clock
        self.writes = []
        self.fail = False
    def write(self, device, data, required=False):
        self.writes.append((self.clock.now, device, data))
        return not self.fail
    def close(self): pass

class CanLoadTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.hub = Hub(self.clock)
        self.r = Receiver(hub=self.hub, gnss_mode='none')
        self.patch = patch('service.time.monotonic', self.clock)
        self.patch.start()
        self.addCleanup(self.patch.stop)
        self.addCleanup(self.r.hypack_udp.close)

    def cmd(self, surge=1000, esc=False, mode=1):
        return Command(mode=mode, surge=surge, limit=3600, esc=esc)

    def at(self, dt, cmd):
        self.clock.now = 10.0 + dt
        self.r.apply(cmd)

    def frames(self):
        return [(t, data) for t, device, data in self.hub.writes if device == 'motor']

    def test_60_second_constant_10hz_has_600_can_frames(self):
        for i in range(600): self.at(i/10, self.cmd())
        tx = self.frames()
        self.assertEqual(len(tx), 150)
        self.assertEqual(sum(d.count(b'\r') for _,d in tx), 600)
        self.assertTrue(all(d == thruster_frames((NEUTRAL+1000,)*4) for _,d in tx))
        self.assertTrue(all(abs(b[0]-a[0]-CAN_TX_PERIOD)<1e-8 for a,b in zip(tx,tx[1:])))

    def test_60_second_varying_10hz_drops_old_intermediate_commands(self):
        for i in range(600): self.at(i/10, self.cmd(1+i))
        tx = self.frames()
        self.assertEqual(sum(d.count(b'\r') for _,d in tx), 600)
        self.assertEqual([d for _,d in tx], [thruster_frames((NEUTRAL+1+i,)*4) for i in range(0,600,4)])

    def test_stop_immediate_and_repeat_neutral_limited(self):
        self.at(0, self.cmd())
        self.at(.05, self.cmd(mode=0))
        self.assertEqual(self.frames()[-1],(10.05,thruster_frames(N)))
        self.at(.10, self.cmd(mode=0))
        self.at(.20, self.cmd(0))
        self.assertEqual(len(self.frames()),2)
        self.at(.45, self.cmd(0))
        self.assertEqual(len(self.frames()),3)

    def test_manual_key_release_immediate(self):
        self.at(0, self.cmd())
        self.at(.01, self.cmd(0))
        self.assertEqual(self.r.snapshot.thrust,N)
        self.assertEqual(len(self.frames()),2)

    def test_switches_bypass_motion_rate_limit(self):
        self.at(0, self.cmd(0))
        self.at(.05, self.cmd(1000,esc=True))
        self.assertIn((10.05,esc_frames(True)),self.frames())
        self.assertEqual(self.frames()[-1][1],thruster_frames((NEUTRAL+1000,)*4))
        self.at(.06, self.cmd(0,esc=False))
        self.assertIn((10.06,esc_frames(False)),self.frames())
        self.assertEqual(self.frames()[-1][1],thruster_frames(N))

    def test_failed_writes_no_retry_storm_and_stop_still_immediate(self):
        self.hub.fail=True
        self.at(0,self.cmd())
        for i in (1,2,3): self.at(i/10,self.cmd())
        self.assertEqual(len(self.frames()),1)
        self.hub.fail=False
        self.at(.31,self.cmd(0))
        self.assertEqual(len(self.frames()),2)
        self.assertEqual(self.frames()[-1][1],thruster_frames(N))

    def test_no_catchup_after_gap_and_fresh_command_only(self):
        self.at(0,self.cmd(500))
        self.clock.now+=10
        self.assertEqual(len(self.frames()),1)
        self.r.apply(self.cmd(700))
        self.assertEqual(len(self.frames()),2)
        self.assertEqual(self.frames()[-1][1],thruster_frames((NEUTRAL+700,)*4))
        self.r.apply(self.cmd(900))
        self.assertEqual(len(self.frames()),2)

    def test_disconnect_neutral_bypasses_limit_and_shutdown_blocks_commands(self):
        self.at(0,self.cmd())
        self.clock.now=10.01
        self.r.close()
        self.assertEqual(self.frames()[-1][1],thruster_frames(N))
        count=len(self.frames())
        self.at(.02,self.cmd(3000))
        self.assertEqual(len(self.frames()),count)

    def test_rx_passive_and_old_channel_filter_preserved(self):
        p=MotorParser()
        data=b'7fff27107fff0000\r'
        self.assertEqual(len(p.feed(b'e000600068'+data)),0)
        readings=p.feed(b'e000500068'+data)
        self.assertEqual(len(readings),1)
        self.r._motor(readings[0])
        self.assertEqual(self.r.snapshot.motor.voltage,30.0)
        self.assertEqual(len(self.frames()),0)
        self.assertEqual(len(self.r.telemetry()),55)

if __name__=='__main__': unittest.main()
