"""Field regression for 2026-11-24 100-degree WP1 alignment failure.
Motor values are COMMAND WORDS, not measured thrust/RPM.
"""
from dataclasses import replace
import unittest
from wp_guidance import WPController,WPGains,NavSample,move_ne
from wp_mixer_reference import mix,NEUTRAL

HOME=(35.1133083,129.0462820)
TARGET=move_ne(HOME, 10.6, 3.5)

def sample(yaw,t,e=0,n=0,speed=.1):
    return NavSample(*move_ne(HOME,e,n),yaw,True,t,speed)

class FieldRegression(unittest.TestCase):
    def test_large_initial_heading_error_always_pure_yaw(self):
        c=WPController()
        c.start([TARGET],sample(-29.324,0),now=0)
        cmds=[]
        for i in range(1,35):
            t=i*.1
            nav=sample(-29.324+2.1*t,t,e=-0.02*t,n=0.01*t)
            step=c.step(nav,now=t)
            self.assertEqual(c.phase,'align')
            self.assertEqual((step.surge,step.sway),(0,0))
            self.assertGreater(step.yaw,0)
            self.assertLessEqual(step.yaw,2880)
            delta=[p-NEUTRAL for p in mix(step.surge,step.sway,step.yaw,3600)]
            self.assertEqual(delta,[step.yaw,step.yaw,-step.yaw,-step.yaw])
            cmds.append(step.yaw)
        self.assertGreaterEqual(max(cmds),2800)  # old command capped at 1980
        self.assertLessEqual(cmds[0],350)        # ramp (no step to 2880)

    def test_small_angle_rate_damping_and_settle(self):
        c=WPController();c.start([move_ne(HOME,0,30)],sample(90,0),now=0)
        # 90 deg error to 0 deg target, now heading approaches target
        for t,y in [(0.1,90),(0.2,88),(0.3,80),(0.4,70),(.5,60),(.6,45)]:
            x=c.step(sample(y,t),now=t)
            self.assertEqual((x.surge,x.sway),(0,0))
        for t in [1,1.1,2.1,3.5,4.2]:
            x=c.step(sample(2,t),now=t)
        self.assertEqual(c.phase,'follow')

    def test_abnormal_drift_pauses_without_fighting_yaw(self):
        c=WPController();c.start([TARGET],sample(-30,0),now=0)
        x=c.step(sample(-30,.1,e=6.5),now=.1)
        self.assertFalse(c.active)
        self.assertIn('6m',x.status)
        self.assertEqual((x.surge,x.sway,x.yaw),(0,0,0))

    def test_timeout_retains_low_speed_departure(self):
        c=WPController(WPGains(turn_timeout_s=5))
        c.start([TARGET],sample(-30,0),now=0)
        x=c.step(sample(-30,5.1),now=5.1)
        self.assertIn('시간 초과',x.status)
        self.assertEqual(c.phase,'follow')
        y=c.step(sample(-30,5.2),now=5.2)
        self.assertLessEqual(y.surge,1080)

    def test_configurable_limit_cannot_overdrive(self):
        self.assertEqual(round(WPGains().align_max_yaw_fraction*3600),2880)
        with self.assertRaises(ValueError):WPGains(align_max_yaw_fraction=1.5).validate()
        c=WPController(WPGains(align_max_yaw_fraction=.55))
        c.start([TARGET],sample(-30,0),now=0)
        for i in range(1,30):
            x=c.step(sample(-30,.1*i),now=.1*i)
        self.assertLessEqual(x.yaw,1980)

if __name__ == '__main__':unittest.main()
