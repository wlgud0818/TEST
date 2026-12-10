"""SAC4 BaseID+3 battery current decode and UI visibility regression."""
import os
import struct
import sys
import unittest
sys.path.insert(0, os.path.dirname(os.path.dirname(__file__)))
from hardware import MotorParser, MotorState
from service import Receiver
from protocol import STATE_LEN


def sac4_reply(packet_kind, payload):
    assert len(payload) == 8
    # Matches the ASCII adapter's 27-byte reply, not a direct CAN frame.
    return (f'e0005000{packet_kind}8'.encode('ascii') + payload.hex().encode('ascii') + b'\r')


def battery_frame(value, mt=37, ct=41):
    raw = bytes([mt+55, ct+55]) + struct.pack('>HHH', 123, 456, value)
    return sac4_reply('7', raw)


class TestSac4BatteryCurrent(unittest.TestCase):
    def test_battery_frame_layout_and_signed_amperes(self):
        p=MotorParser()
        replies=p.feed(battery_frame(32767+800))
        self.assertEqual(len(replies), 1)
        self.assertEqual(replies[0].battery_current_raw,33567)
        self.assertAlmostEqual(replies[0].battery_current,15.0)
        self.assertEqual(replies[0].di_input,123)
        self.assertEqual(replies[0].ad_input,456)
        self.assertEqual(replies[0].motor_temp,37)
        self.assertEqual(replies[0].controller_temp,41)

    def test_negative_charging_current(self):
        reply=MotorParser().feed(battery_frame(32767-400))[0]
        self.assertAlmostEqual(reply.battery_current, -7.5)

    def test_zero_current_and_no_data_are_distinct(self):
        p=MotorParser()
        self.assertIsNone(p.state.battery_current)
        reply=p.feed(battery_frame(32767))[0]
        self.assertEqual(reply.battery_current,0.)
        reply=p.feed(battery_frame(65535))[0]
        self.assertIsNone(reply.battery_current)
        self.assertIsNone(reply.battery_current_raw)

    def test_nondefault_controller_calibration(self):
        p=MotorParser(battery_a_per_count=1/54.61496,battery_zero_raw=32767)
        reply=p.feed(battery_frame(32767+546))[0]
        self.assertAlmostEqual(reply.battery_current,546/54.61496)

    def test_split_concat_noise_and_motor_current_unmodified(self):
        p=MotorParser()
        motor=sac4_reply('6', struct.pack('>HHHH',32767,10000,32767,0))
        battery=battery_frame(32767+160)
        self.assertEqual(p.feed(b'noise'+motor[:15]),[])
        readings=p.feed(motor[15:]+battery+battery)
        self.assertEqual(len(readings),3)
        self.assertAlmostEqual(readings[0].voltage,30.0)
        self.assertAlmostEqual(readings[1].battery_current,3.0)
        self.assertAlmostEqual(readings[2].battery_current,3.0)

    def test_invalid_scale_fails_fast(self):
        for scale in (0.,-1.,10.):
            with self.assertRaises(ValueError): MotorParser(battery_a_per_count=scale)

    def test_service_55_byte_telemetry_amperes_and_empty(self):
        class Hub:
            gnss_status='미사용 (정상)'
            def write(self,*a,**kw):return True
            def close(self):pass
            def set_gnss_mode(self,*a):return True
        receiver=Receiver(hub=Hub(),gnss_mode='none')
        self.assertEqual(len(receiver.telemetry()),STATE_LEN)
        self.assertEqual(struct.unpack_from('>f',receiver.telemetry(),44)[0],0.)
        receiver._motor(MotorParser().feed(battery_frame(32767+800))[0])
        status=receiver.telemetry()
        self.assertEqual(len(status),STATE_LEN)
        self.assertAlmostEqual(struct.unpack_from('>f',status,44)[0],15.0)


@unittest.skipUnless(sys.platform=='win32' or os.environ.get('DISPLAY'), 'Tk requires a display')
class TestCurrentUi(unittest.TestCase):
    def setUp(self):
        from app import Application
        from service import Receiver
        class Hub:
            gnss_status='미사용 (정상)'
            def close(self):pass
            def write(self,*a,**kw):return True
            def set_gnss_mode(self,*a):return True
        self.app=Application(start_hardware=False,receiver=Receiver(hub=Hub(),gnss_mode='none'))
        self.app.root.geometry('1050x735+20+20')
        self.app.root.update()

    def tearDown(self):self.app.close()

    def test_current_display_has_units_and_unavailable_state(self):
        self.assertEqual(self.app.status_values['batt'].cget('text'),'--')
        self.app.receiver._motor(MotorParser().feed(battery_frame(32767+800))[0])
        self.app.refresh()
        self.assertEqual(self.app.status_values['batt'].cget('text'),'+15.000 A')

    def test_event_log_grows_from_compact_auxiliary_bar(self):
        self.assertGreater(self.app.log_widget.winfo_height(),180)
        self.assertLess(self.app.root.winfo_width(),1100)
        self.assertIn('EVENT LOG', self.app.log_widget.master.winfo_children()[0].winfo_children()[0].cget('text'))

if __name__=='__main__': unittest.main()
