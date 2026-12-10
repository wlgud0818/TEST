import io
from pathlib import Path
from tempfile import TemporaryDirectory
from datetime import datetime
from types import SimpleNamespace
import unittest

from data_logger import DataLogger
from wp_guidance import WPController, WPGains, NavSample

class StopCauseRegressionTests(unittest.TestCase):
    def test_6m_cte_stop_is_not_a_sensor_fault(self):
        wp=WPController(WPGains())
        p=NavSample(35.1131956,129.0458859,36.0,True,100.0,1.0)
        wp.start([(35.1134398,129.0461050)],p,now=100)
        # Setup a follow leg where cross track is more than 6 m.
        wp._phase='follow'; wp._leg_start=(p.latitude,p.longitude)
        wp._leg_heading=36.0
        # Move vessel left of intended NE course by >6m with a still-valid sensor.
        # 10m north shifts cross left (north-west normal) for NE route.
        off=NavSample(p.latitude+0.000125,p.longitude,36.,True,100.2,1.0)
        result=wp.step(off,now=100.2)
        self.assertFalse(wp.active)
        self.assertIn('CTE 6m',result.status)
        self.assertNotIn('센서',result.status)
        self.assertEqual(result.surge,0)
        self.assertEqual(result.sway,0)
        self.assertEqual(result.yaw,0)

    def test_operator_gui_shows_actual_stop_reason(self):
        import tkinter as tk
        from app import OperatorApp
        root=tk.Tk()
        try:
            app=OperatorApp(root)
            app.wp.active=False
            app.wp.awaiting_choice=False
            app._show_wp_progress(SimpleNamespace(waypoint_number=1,
                status='CTE 6m 이상 이탈: WP 중지 · 운용자 확인'))
            self.assertIn('CTE 6m',app.wp_state_text.get())
            self.assertNotIn('센서/상태 확인 필요',app.wp_state_text.get())
        finally:
            root.destroy()

    def test_terminal_wp_trace_preserves_cause(self):
        with TemporaryDirectory() as td:
            log=DataLogger(td)
            log.start(datetime(2026,11,24,14,21,54),monotonic=100)
            step=dict(phase='follow',wp=1,status='CTE 6m 이상 이탈: WP 중지 · 운용자 확인',
                      cte=6.02,distance=16.4,surge=0,sway=0,yaw=0)
            log.wp_snapshot(step=step,limit=3600)
            log.event('WP_STOP: '+step['status']+' | B1_age=0.062s B2_age=0.051s B2_flag=A INS_yaw_valid=1',
                      None,telemetry_age_s=0.062,ordered_points=[])
            p=log.stop()
            wp_text=(p.parent/'wp_control.tsv').read_text(encoding='utf-8')
            ev_text=p.read_text(encoding='utf-8')
            self.assertIn('CTE 6m 이상',wp_text)
            self.assertIn('WP_STOP:',ev_text)
            self.assertIn('B2_age=',ev_text)

if __name__ == '__main__':unittest.main()
