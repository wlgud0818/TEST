"""Regression tests for all-zero motor telemetry after optional current decoder changes."""
import importlib
import os
import struct
import sys
import unittest
from unittest.mock import patch

sys.path.insert(0, os.path.dirname(os.path.dirname(__file__)))
import sac4_config
import hardware
from hardware import MotorParser, SerialHub
from service import Receiver


def wire(kind: str, payload: bytes) -> bytes:
    return f'e0005000{kind}8'.encode() + payload.hex().encode() + b'\r'


class Port:
    def __init__(self, chunks, hub):
        self.chunks = list(chunks)
        self.hub = hub
        self.is_open = True
    @property
    def in_waiting(self):
        return len(self.chunks[0]) if self.chunks else 0
    def read(self, n):
        if self.chunks:
            return self.chunks.pop(0)
        self.hub.stop.set()
        return b''


class TestRegression(unittest.TestCase):
    def test_live_motor_feedback_rpm_voltage_motor_current_and_battery(self):
        logs, states = [], []
        hub = SerialHub(on_motor=states.append, on_log=logs.append, gnss_mode='none')
        # rpm=+305, battery voltage=30V, motor current=+7.5A
        base = wire('6', struct.pack('>HHHH', 32767+1000, 10000, 32767+400, 0))
        aux  = wire('7', bytes([92, 96]) + struct.pack('>HHH', 123, 456, 32767+800))
        hub.ports['motor'] = Port([base[:10], base[10:], aux], hub)
        hub._read_motor()
        self.assertEqual(hub.motor_rx_bytes,54)
        self.assertEqual(hub.motor_rx_frames,2)
        self.assertTrue(states[-1].has_motor_feedback)
        self.assertTrue(states[-1].has_aux_feedback)
        self.assertAlmostEqual(states[-1].rpm,305.)
        self.assertAlmostEqual(states[-1].voltage,30.)
        self.assertAlmostEqual(states[-1].current,7.5)
        self.assertAlmostEqual(states[-1].battery_current,15.)
        self.assertTrue(any('feedback OK' in x for x in logs))

    def test_one_invalid_battery_config_does_not_stop_com3(self):
        orig = hardware.MotorParser
        motor = wire('6', struct.pack('>HHHH', 32767+100, 12345, 32767+100, 0))
        logs, readings = [], []
        hub = SerialHub(on_motor=readings.append, on_log=logs.append, gnss_mode='none')
        hub.ports['motor'] = Port([motor],hub)
        with patch('hardware.MotorParser', side_effect=[ValueError('bad battery scaling'),orig()]):
            hub._read_motor()
        self.assertEqual(hub.motor_rx_frames,1)
        self.assertAlmostEqual(readings[0].voltage,12345*.003)
        self.assertTrue(any('scale ignored' in x for x in logs))

    def test_invalid_windows_battery_override_uses_safe_defaults(self):
        with patch.dict(os.environ, {'SAC4_BATTERY_A_PER_COUNT':'not-a-number',
                                     'SAC4_BATTERY_ZERO_RAW':'not-an-int'}):
            importlib.reload(sac4_config)
            self.assertEqual(sac4_config.BATTERY_CURRENT_A_PER_COUNT,0.01875)
            self.assertEqual(sac4_config.BATTERY_CURRENT_ZERO_RAW,32767)
        importlib.reload(sac4_config)

    def test_invalid_battery_reply_preserves_motor_feedback(self):
        p = MotorParser()
        main = wire('6',struct.pack('>HHHH',32767+300, 12000, 32767+50,1))
        invalid_aux = wire('7', bytes([91,92]) + struct.pack('>HHH', 0,0,65535))
        states = p.feed(main+invalid_aux)
        self.assertTrue(states[-1].has_motor_feedback)
        self.assertAlmostEqual(states[-1].voltage,36.)
        self.assertIsNone(states[-1].battery_current)
        self.assertTrue(states[-1].has_aux_feedback)


@unittest.skipUnless(sys.platform=='win32' or os.environ.get('DISPLAY'), 'Tk requires display')
class TestUi(unittest.TestCase):
    def test_no_frame_shows_missing_not_zero_then_updates_all_fields(self):
        from app import Application
        class Hub:
            gnss_status='미사용 (정상)'
            motor_rx_bytes=0
            motor_rx_frames=0
            motor_last_frame_at=None
            ports={'motor':object()}
            def close(self): pass
            def set_gnss_mode(self,*args):return True
            def write(self,*args,**kwargs):return True
        receiver=Receiver(hub=Hub(),gnss_mode='none')
        app=Application(start_hardware=False,receiver=receiver)
        try:
            app.root.update()
            self.assertEqual(app.status_values['rpm'].cget('text'),'--')
            self.assertEqual(app.status_values['voltage'].cget('text'),'--')
            self.assertIn('대기',app.motor_rx_label.cget('text'))
            frame = wire('6',struct.pack('>HHHH',32767+100, 10000, 32767+400, 0))
            receiver._motor(MotorParser().feed(frame)[0]);app.refresh()
            self.assertIn('30.000 V',app.status_values['voltage'].cget('text'))
            self.assertIn('7.500 A',app.status_values['current'].cget('text'))
        finally:
            app.close()
