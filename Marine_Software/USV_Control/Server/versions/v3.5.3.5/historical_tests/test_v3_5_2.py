"""v3.5.2.1 regression: manual hold gain; old WP state cannot survive new route."""
import unittest
from dataclasses import replace
from control import ManualController, Settings
from wp_guidance import WPController, NavSample, move_ne, WPGains

HOME=(35.075326,129.084603)
def point(e,n): return move_ne(HOME,e,n)
def nav(t=0,e=0,n=0,yaw=0,sog=0):
    return NavSample(*point(e,n),yaw,True,t,sog)

class StrongerManualHold(unittest.TestCase):
    @staticmethod
    def response(settings):
        c=ManualController(settings)
        c.set_enabled(True); c.key_down('W');c._level=2000
        c.set_measured_yaw(0,now=0);c.step(now=0)
        c.set_measured_yaw(3,now=.1);c.step(now=.1)
        return c.heading

    def test_stronger_at_full_speed(self):
        old=Settings(hold_kp_ratio_per_degree=.02,hold_kd_ratio_per_dps=.0025,hold_max_ratio=.20)
        new=Settings()
        self.assertEqual(new.hold_kp_ratio_per_degree,.04)
        self.assertEqual(new.hold_max_ratio,.35)
        self.assertGreater(abs(self.response(new)),abs(self.response(old)))

    def test_bound_at_low_throttle(self):
        c=ManualController(Settings(speed_gain=1))
        c.set_enabled(True);c.key_down('W')
        c.set_measured_yaw(30,now=0);c.step(now=0)
        c.set_measured_yaw(40,now=.1);c.step(now=.1)
        self.assertLessEqual(abs(c.heading),round(abs(c.surge)*c.settings.hold_max_ratio))

    def test_operator_yaw_owns_turn(self):
        c=ManualController();c.set_enabled(True)
        c.key_down('W');c.key_down('Q');c._level=2000;c.set_measured_yaw(0,now=0)
        c.step(now=0);self.assertIsNone(c.hold_reference)
        self.assertLess(c.heading,0)

class RouteRestart(unittest.TestCase):
    def test_restart_after_aborted_brake_uses_only_new_leg(self):
        c=WPController()
        routeA=[point(0,10),point(12,10)]
        c.start(routeA,nav(),now=0)
        brake=c.step(nav(t=.1,n=8.4,sog=.8),now=.1)
        self.assertEqual(c.phase,'brake')
        self.assertEqual(c.index,1)
        self.assertEqual(brake.status,'WP 정지 중')
        c.stop('운항자 경로 교체')
        routeB=[point(0,55),point(0,75)]
        c.start(routeB,nav(t=10,n=8.4,yaw=0),now=10)
        self.assertEqual(c.phase,'follow')
        self.assertEqual(c.index,0)
        self.assertIsNone(c.turn_heading)
        self.assertEqual(c._alignment_timeout_depart_until,0.0)
        step=c.step(nav(t=10.1,n=8.5,yaw=0),now=10.1)
        self.assertEqual(step.waypoint_number,1)
        self.assertEqual(step.status,'경로 추종')
        self.assertGreater(step.surge,0)
        self.assertEqual(c.start_position, point(0,8.4))

    def test_abort_alignment_resets_45s_timeout_and_hold(self):
        c=WPController()
        c.start([point(0,10),point(12,10)],nav(),now=0)
        c.step(nav(t=.1,n=8.4,sog=.8),now=.1)
        for t in (.2,.6,1.1): c.step(nav(t=t,n=8.4,sog=.1),now=t)
        self.assertEqual(c.phase,'align')
        c._alignment_timeout_depart_until=1000
        c.stop('수동 중지')
        c.start([point(0,45)],nav(t=20,n=8.4),now=20)
        self.assertEqual(c.phase,'follow')
        self.assertEqual(c._alignment_timeout_depart_until,0.0)
        self.assertIsNone(c._turn_stable_since)
        self.assertIsNone(c._hold_previous_position)
        self.assertIsNone(c._align_started_at)
        step=c.step(nav(t=20.1,n=8.5),now=20.1)
        self.assertGreater(step.surge,round(c.gains.speed_limit*.30))

    def test_after_final_choice_can_start_fresh_route(self):
        c=WPController()
        c.start([point(0,8)],nav(),now=0)
        c.step(nav(t=.1,n=7),now=.1)
        self.assertTrue(c.awaiting_choice)
        c.stop('새 경로')
        c.start([point(25,10)],nav(t=1,n=7),now=1)
        self.assertFalse(c.awaiting_choice)
        self.assertTrue(c.active)
        self.assertEqual(c.index,0)
        self.assertEqual(c.phase,'follow')

    def test_invalid_rearm_preserves_active_route(self):
        c=WPController()
        orig=[point(0,25)]
        c.start(orig,nav(),now=0)
        with self.assertRaises(ValueError):
            c.start([point(20,20)],nav(t=2),now=20)
        self.assertTrue(c.active)
        self.assertEqual(c.points,orig)

class UIFeedback(unittest.TestCase):
    def test_wp_progress_labels_and_small_map_marker(self):
        import tkinter as tk
        from app import OperatorApp
        from pathlib import Path
        root=tk.Tk()
        try:
            app=OperatorApp(root)
            app.wp.start([point(0,30),point(0,60)],nav(t=0),now=0)
            step=app.wp.step(nav(t=.1,n=1),now=.1)
            app._show_wp_progress(step)
            self.assertIn('WP 1/2',app.wp_status_text.get())
            self.assertIn('거리',app.wp_state_text.get())
            app.wp.stop()
            self.assertTrue(hasattr(app,'wp_transition_text'))
            map_code=(Path(__file__).resolve().parents[1]/'map_view.py').read_text(encoding='utf8')
            self.assertIn('((14, 0), (-8, 7)',map_code)
        finally:
            app._exiting=True
            root.destroy()

if __name__=='__main__': unittest.main()
