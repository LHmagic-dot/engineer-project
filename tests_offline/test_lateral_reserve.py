"""Lateral headroom, braking continuity and one-shot velocity protection."""
import math
import unittest
from test_race_line import simulate, realign, Runner
from test_line_assist import Rig, FakeClock, fake_monotonic, actions
import drive
from race_line import request_rpm, ZERO


class Lateral(unittest.TestCase):
    def test_peak_and_original_guard(self):
        from race_observation import WHEEL_TRIP_RPM
        self.assertEqual(WHEEL_TRIP_RPM,85)
        for k in ('W','S','A','D','WA','WD','SA','SD'):
            self.assertEqual(request_rpm(actions(k)),80 if k in ('W','S') else 72)
        for key in ('A','D'):
            with self.subTest(key=key),fake_monotonic(FakeClock()) as clock:
                rig=realign(Rig(clock,key,peak=80))
                rig.goal=drive.wheel_speeds(*drive.axes_from_actions(rig.keys),80,rig.cfg)
                self.assertEqual(rig.tick(),ZERO)
                self.assertTrue(rig.h.line_fault)
            with fake_monotonic(FakeClock()) as clock:
                rig=realign(Rig(clock,key,peak=80))
                for i in range(25):
                    rig.tick(i*.4)
                rig.m[3].speed_at=clock()
                rig.m[3].rpm=86
                self.assertEqual(rig.tick(10,wheel=False),ZERO)
                self.assertEqual(rig.h.line_fault,'轮速异常')
                self.assertEqual(rig.tick(11),ZERO)

    def test_compensation_follows_observed_drift_only(self):
        h=Runner()
        h.unit=(0.,1.)
        h.along=30.
        for sign in (-1,1):
            h.cross_mm=sign*2.8
            h.side_rate=sign*7
            self.assertEqual(h._pair_feed(40.,sign*2.,h.side_rate),sign*8.)
            h.side_rate*=-1
            self.assertEqual(h._pair_feed(40.,sign*2.,h.side_rate),0.)
        h.along=100.
        h.cross_mm,h.side_rate=2.,5.
        self.assertEqual(h._pair_feed(40.,2.,5.),0.)

    def test_slew_applied_to_individual_wheels_after_trim(self):
        for key in ('A','D'):
            with self.subTest(key=key),fake_monotonic(FakeClock()) as clock:
                rig=realign(Rig(clock,key,peak=80))
                prev=ZERO
                peak=0
                for i in range(123):
                    out=rig.tick(.026*min(i,70)**2+max(0,i-70)*3.,3.4*math.sin(.12*i))
                    self.assertIsNone(rig.h.reason)
                    self.assertLessEqual(max(map(abs,out.values())),72)
                    self.assertLessEqual(max(abs(out[w])-abs(prev[w]) for w in out),4)
                    peak=max(peak,max(map(abs,out.values())))
                    prev=out
                self.assertEqual(peak,72)

if __name__=='__main__':
    unittest.main()
