import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(__file__)))
import unittest
import socket
import time
import struct
from protocol import *
from hardware import *
from sensors import *
from service import Receiver


def packet(mode=1, surge=0, sway=0, yaw=0, limit=2000, relay=0, esc=0):
    return HEAD + bytes([mode]) + struct.pack('>iii',surge,sway,yaw) + struct.pack('>f',42.) + b'\0' + bytes([relay,esc]) + struct.pack('>ii',limit,1) + bytes(11) + TAIL


class FakeHub:
    def __init__(self): self.writes=[]
    def open(self): pass
    def write(self,k,v,required=False): self.writes.append((k,v));return True
    def close(self): pass


class TestProtocol(unittest.TestCase):
    def test_packet_length(self): self.assertEqual(len(packet()), 47)
    def test_fields(self):
        a=parse_command(packet(surge=1600,yaw=-400,relay=1,esc=1))
        self.assertEqual((a.surge,a.sway,a.yaw_rate,a.limit,a.relay,a.esc),(1600,0,-400,2000,True,True))
    def test_fragmentation(self):
        f=CommandFramer();p=packet(surge=1600,yaw=-400)
        self.assertEqual(f.feed(p[:23]),[])
        self.assertEqual(f.feed(p[23:])[0].yaw_rate,-400)
    def test_coalesced(self): self.assertEqual(len(CommandFramer().feed(packet()*3)),3)
    def test_noise(self): self.assertEqual(len(CommandFramer().feed(b'hello'+packet())),1)
    def test_reject_wp(self):
        p=bytearray(packet()); p[3]=3
        with self.assertRaises(ValueError): parse_command(bytes(p))
    def test_state_packet(self):
        p=encode_status(latitude=35.4,yaw=90,valid=ord('A'))
        self.assertEqual(len(p),55)
        self.assertAlmostEqual(struct.unpack_from('>f',p,4)[0],35.4,4)
        self.assertEqual(p[48],ord('A'))

class TestMotors(unittest.TestCase):
    def test_w(self): self.assertEqual(mix(2000,0,0,2000),(34767,)*4)
    def test_wq(self): self.assertEqual(mix(1600,0,-400,2000),(33967,34367,34367,34367))
    def test_we(self): self.assertEqual(mix(1600,0,400,2000),(34367,34367,34367,33967))
    def test_bow_only_for_q(self):
        self.assertEqual(mix(1600,0,-400,2000), (33967,34367,34367,34367))
    def test_bow_only_for_e(self):
        self.assertEqual(mix(1600,0,400,2000), (34367,34367,34367,33967))
    def test_reverse_bow_only(self):
        self.assertEqual(mix(-1600,0,-400,2000), (31567,31167,31167,31167))
    def test_percent_limits(self):
        self.assertEqual(thrust_percent(NEUTRAL,2000), 0.)
        self.assertEqual(thrust_percent(NEUTRAL+2000,2000), 100.)
        self.assertEqual(thrust_percent(NEUTRAL-1000,2000), -50.)
        self.assertEqual(thrust_percent(NEUTRAL+4000,2000), 100.)
        self.assertEqual(thrust_percent(NEUTRAL+1000,0), 0.)
    def test_s(self): self.assertEqual(mix(-1000,0,0,2000),(31767,)*4)
    def test_q(self): self.assertEqual(mix(0,0,-1000,2000),(31767,31767,33767,33767))
    def test_clamp(self): self.assertEqual(mix(3000,0,0,1000),(33767,)*4)
    def test_limit_negative(self): self.assertEqual(mix(1000,0,0,-1000),(33767,)*4)
    def test_frames(self):
        b=thruster_frames((32767,32767,32767,32767))
        self.assertEqual(b,b'e0005006567fff00000000\re0006006567fff00000000\re0007006567fff00000000\re0008006567fff00000000\r')
    def test_esc(self): self.assertIn(b'e00050064101\r',esc_frames(True))
    def test_motor_reply_decode(self):
        # Controller's ASCII 27-byte reply (10-byte prefix, 16-byte hex, CR).
        raw = (0x7fff).to_bytes(2,'big') + (10000).to_bytes(2,'big') + (0x7fff).to_bytes(2,'big') + (0x7fff).to_bytes(2,'big')
        frame = b'e000500068' + raw.hex().encode() + b'\r'
        self.assertEqual(len(frame),27)
        state = MotorParser().feed(frame)
        self.assertEqual(len(state),1)
        self.assertEqual(state[0].rpm,0)
        self.assertAlmostEqual(state[0].voltage,30.0)
    def test_stop(self):
        h=FakeHub();s=Receiver(hub=h);s.apply(parse_command(packet(mode=0)))
        self.assertEqual(h.writes[-1][1],thruster_frames((NEUTRAL,)*4))
    def test_apply(self):
        h=FakeHub();s=Receiver(hub=h);s.apply(parse_command(packet(surge=1600,yaw=-400)))
        self.assertEqual(h.writes[-1][1],thruster_frames((33967,34367,34367,34367)))
    def test_switch(self):
        h=FakeHub();s=Receiver(hub=h);s.apply(parse_command(packet(relay=1,esc=1)))
        self.assertIn(('relay',b'n'),h.writes)
        self.assertIn(('motor',esc_frames(True)),h.writes)
    def test_no_redundant_switch(self):
        h=FakeHub();s=Receiver(hub=h);c=parse_command(packet(relay=1,esc=1));s.apply(c);s.apply(c)
        self.assertEqual(sum(1 for x in h.writes if x==('relay',b'n')),1)
    def test_winch(self):
        h=FakeHub();s=Receiver(hub=h);self.assertTrue(s.set_winch(True));self.assertIn(('winch',b'n'),h.writes)

class TestGnss(unittest.TestCase):
    def test_gprmc(self):
        n=Navigation();self.assertTrue(update_nav(n,'$GPRMC,000001,A,3504.000,N,12905.000,E,2.4,0,0'))
        self.assertAlmostEqual(n.latitude,35+4/60)
        self.assertAlmostEqual(n.longitude,129+5/60)
        self.assertEqual(n.valid,65)
    def test_vnins(self):
        n=Navigation();self.assertTrue(update_nav(n,'$VNINS,1,2,3,150.0,-1.5,3.4,0'))
        self.assertEqual((n.yaw,n.pitch,n.roll),(150.,-1.5,3.4))
    def test_invalid_fix(self):
        n=Navigation(latitude=35.);update_nav(n,'$GPRMC,000001,V,3504.000,N,12905.000,E,0,0,0')
        self.assertEqual(n.latitude,35.)
    def test_southwest(self): self.assertLess(degree_minutes('3504.000','S'),0)

class TestNetwork(unittest.TestCase):
    def test_tcp_end_to_end(self):
        h=FakeHub();srv=Receiver('127.0.0.1',0,hub=h)
        srv.start(open_hardware=False)
        for _ in range(30):
            if srv.server is not None: break
            time.sleep(.03)
        self.assertIsNotNone(srv.server)
        port=srv.server.getsockname()[1]
        try:
            with socket.create_connection(('127.0.0.1',port),timeout=2) as conn:
                p=packet(surge=1600,yaw=-400)
                conn.sendall(p[:9]);conn.sendall(p[9:])
                data=b''
                while len(data)<55:
                    data+=conn.recv(55-len(data))
                self.assertEqual(len(data),55)
                self.assertEqual(data[:4],HEAD+b'\xb1')
                self.assertEqual(srv.snapshot.thrust,(33967,34367,34367,34367))
        finally: srv.close()

if __name__=='__main__': unittest.main()
