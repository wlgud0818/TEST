"""Tkinter source switch and display regression; auto-skips on headless build bots."""
import os
import sys
import unittest
sys.path.insert(0, os.path.dirname(os.path.dirname(__file__)))

from hardware import NEUTRAL
from service import Receiver
from sensors import Navigation


class DummyHub:
    def __init__(self):
        self.gnss_status = 'COM5 수신 대기'
        self.gnss_mode = 'ins'
        self.writes=[]
    def open(self): pass
    def close(self): pass
    def write(self,*args,**kwargs):
        self.writes.append(args)
        return True
    def set_gnss_mode(self, mode):
        self.gnss_mode = mode
        self.gnss_status = '미사용 (정상)' if mode == 'none' else ('COM10 수신 대기' if mode == 'gps' else 'COM5 수신 대기')
        return True


@unittest.skipUnless(sys.platform == 'win32' or os.environ.get('DISPLAY'),
                     'Tk requires a display')
class TestUi(unittest.TestCase):
    def setUp(self):
        from app import Application
        self.hub = DummyHub()
        self.receiver = Receiver(hub=self.hub)
        self.app = Application(start_hardware=False, receiver=self.receiver)
        self.app.root.update()

    def tearDown(self):
        self.app.close()

    def test_thrusters_visual_location(self):
        # Physical corner assignment must never be channel order 1,2,3,4.
        self.assertIn('선수 좌현',self.app.gauges[1].name)
        self.assertIn('선수 우현',self.app.gauges[4].name)
        self.assertIn('선미 좌현',self.app.gauges[3].name)
        self.assertIn('선미 우현',self.app.gauges[2].name)
        self.assertLess(self.app.gauges[1].winfo_rooty(), self.app.gauges[3].winfo_rooty())
        self.assertLess(self.app.gauges[4].winfo_rooty(), self.app.gauges[2].winfo_rooty())
        self.assertLess(self.app.gauges[1].winfo_rootx(), self.app.gauges[4].winfo_rootx())
        self.assertLess(self.app.gauges[3].winfo_rootx(), self.app.gauges[2].winfo_rootx())

    def test_none_source_clears_screen_but_keeps_thrust(self):
        self.receiver.snapshot.nav = Navigation(latitude=35.0, longitude=129.0, valid=ord('A'), has_rmc=True)
        self.receiver.snapshot.thrust = (NEUTRAL+500,) * 4
        self.app.gnss_value.set('미사용  |  GNSS 없음')
        self.app.change_gnss()
        self.assertEqual(self.receiver.gnss_mode, 'none')
        self.assertEqual(self.app.status_values['lat'].cget('text'), '--')
        self.assertEqual(self.app.status_values['yaw'].cget('text'), '--')
        self.assertEqual(self.app.gauges[1].raw, NEUTRAL + 500)

    def test_gps_mode_position_without_ins_attitude(self):
        self.app.gnss_value.set('GPS  |  COM10 · 4800')
        self.app.change_gnss()
        self.receiver._gnss('$GPGGA,000001,3504.000,N,12905.000,E,1,04,1.0,0.0,M')
        self.receiver._gnss('$GPRMC,000001,A,3504.000,N,12905.000,E,2.4,0.0')
        self.app.refresh()
        self.assertIn('35.',self.app.status_values['lat'].cget('text'))
        self.assertEqual(self.app.status_values['yaw'].cget('text'), '--')

    def test_all_control_panels_visible(self):
        self.app.root.geometry('1050x735+0+0')
        self.app.root.update()
        self.assertGreaterEqual(self.app.gnss_combo.winfo_rooty(), 0)
        self.assertGreaterEqual(self.app.log_widget.winfo_rooty(), 0)
        self.assertLess(self.app.log_widget.winfo_rooty() + self.app.log_widget.winfo_height(),
                        self.app.root.winfo_rooty() + self.app.root.winfo_height())
        self.assertEqual(set(self.app.toggle_vars), {'relay','esc','winch'})


if __name__ == '__main__': unittest.main()
