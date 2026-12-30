"""Straight-only OPS feedforward, braking and release. No serial access."""
import math
import unittest
from test_race_line import simulate, Runner, realign
from test_line_assist import Rig, FakeClock, fake_monotonic
from race_line import ZERO


class AxialControl(unittest.TestCase):
    def test_straight_unequal_pairs_use_new_encoder_sweeps(self):
        for key in ('W', 'S'):
            for ratio in (.946, 1.054):
                with self.subTest(key=key,ratio=ratio):
                    res=simulate(key,grip=ratio)
                    self.assertIsNone(res['fault'])
                    self.assertLess(res['peak'],2.2)
                    self.assertLess(abs(res['s']-800.),3)
                    self.assertLess(abs(res['e']),2)
                    self.assertLessEqual(res['rpm'],80)
                    self.assertEqual(res['log'][-1][4],ZERO)

    def test_crawl_and_lag(self):
        # Reference case for the two 800 mm runs. Do not improve the timer
        # by truncating the traveled distance.
        for key in ('W','S'):
            r=simulate(key,grip=.949,bias=.003,yaw_rate=.12,lag=.095,delay=.04)
            self.assertIsNone(r['fault'])
            self.assertLess(r['time'],4.8)
            self.assertLess(abs(r['s']-800),2)
            self.assertLess(r['peak'],2.2)
            self.assertEqual(r['rpm'],80)

    def test_braking_never_holds_above_new_envelope(self):
        with fake_monotonic(FakeClock()) as c:
            r=realign(Rig(c,'S',peak=80))
            caught=0
            for j in range(195):
                s=0.5*j*j*.082 if j<75 else 230.625+(j-75)*5.8
                u=r.tick(s)
                if r.h.finished:
                    break
                if r.h.braking:
                    self.assertLessEqual(max(map(abs,u.values())),round(r.h.limit))
                    caught+=1
            self.assertFalse(r.h.line_fault)
            self.assertGreater(caught,30)

    def test_launch_does_not_accumulate_whole_refresh_intervals(self):
        for k in ('W','S'):
            with self.subTest(k=k),fake_monotonic(FakeClock()) as c:
                r=realign(Rig(c,k,peak=80))
                old=ZERO
                for i in range(92):
                    u=r.tick(.04*min(75,i)**2+max(0,i-75)*5,
                             2.2*math.sin(.09*i),.25*math.sin(.11*i))
                    self.assertFalse(r.h.reason)
                    if r.h.phase=='加速':
                        self.assertLessEqual(max(abs(u[w])-abs(old[w]) for w in old),2)
                    old=u
                self.assertEqual(max(map(abs,old.values())),80)

    def test_weak_sweep_rejected_and_reset(self):
        h=Runner()
        h.unit=(1.,0.)
        h.race_active=True
        h.distance=800
        for i in range(7):
            batch={'LF':(i*.2,0)}
            h.along=40.*i
            h.cross_mm=-1.2*i
            h.observe(batch,dict.fromkeys(ZERO,12000*i),None)
        self.assertLess(h.axial_bias,-.02)
        h.braking=True
        before=h.axial_bias
        h.observe({'LF':(1.4,0)},dict.fromkeys(ZERO,84000),None)
        self.assertEqual(h.axial_bias,before)
        h.reset()
        self.assertEqual(h.axial_bias,0.)

if __name__=='__main__':
    unittest.main()
