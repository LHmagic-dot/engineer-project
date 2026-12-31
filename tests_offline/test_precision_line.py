"""OPS50 closed-loop invariants, simulated wheel sensors only."""
import unittest
from unittest.mock import patch

from line_assist import ZERO
from test_line_assist import Rig,FakeClock,fake_monotonic
from test_race_line import realign
from manual_line import ManualLine
from precision_line import PrecisionLine


class DistanceControl(PrecisionLine):
    def control(self,*args):
        return self.translate(*args,distance=800)


class ClosedLoop(unittest.TestCase):
    def test_braking_wins_over_previous_output_on_every_tick(self):
        for key in ('W','S','A','D','WA','WD','SA','SD'):
            with self.subTest(key=key), fake_monotonic(FakeClock()) as c:
                rig=realign(Rig(c,key,peak=80))
                h=rig.h=DistanceControl()
                n=excess=0
                for i in range(225):
                    s=.04*i*i if i<75 else 225+(i-75)*5.
                    out=rig.tick(s)
                    if h.finished or h.line_fault:
                        self.assertEqual(out,ZERO)
                        break
                    if h.braking:
                        n+=1
                        cap=h.traction.bound(round(h.limit))
                        excess+=int(max(map(abs,out.values()))>cap)
                self.assertIsNone(h.line_fault)
                self.assertTrue(h.finished)
                self.assertGreater(n,5)
                self.assertEqual(excess,0)

    def test_release_trim_respects_rise_and_zero_is_immediate(self):
        for unit,step in [((1,0),2),((0,-1),4)]:
            h=PrecisionLine()
            h.unit=unit
            h.distance=800
            h.race_active=h.braking=True
            h.held_out=dict.fromkeys(ZERO,-12)
            h.limit=22
            base=dict.fromkeys(ZERO,-22)
            self.assertEqual(h._remember(1.,base,base),dict.fromkeys(ZERO,-12-step))
            self.assertEqual(h._remember(1.02,base,ZERO),ZERO)

    def test_common_brake_limit_is_not_charged_to_encoder_correction(self):
        h=PrecisionLine()
        h.race_active=h.braking=True
        h.unit=(0,1)
        h.limit=30.
        h.held_out=dict.fromkeys(ZERO,32)
        held=dict(h.held_out,LF=24)
        self.assertEqual(h._remember(1.,h.held_out,held),dict.fromkeys(ZERO,30) | {'LF':24})
        self.assertEqual(h.missing,dict(ZERO, LF=6))

    def test_only_new_and_diverging_strafe_can_preempt_coalescing(self):
        h=PrecisionLine()
        h.unit=(0,-1)
        h.cross_mm=3.
        h.side_rate=20.
        h.cross_trim=6
        h.cross_applied=2
        self.assertFalse(h._allow_hold(40))
        self.assertTrue(h._allow_hold(0))
        h.cross_applied=3
        self.assertTrue(h._allow_hold(40))
        h.cross_applied=2
        h.side_rate=-20.
        self.assertTrue(h._allow_hold(40))
        h.side_rate=20.
        h.unit=(1,0)
        self.assertTrue(h._allow_hold(40))

    def test_only_refresh_traction_when_both_pairs_and_heading_allow(self):
        for elapsed,ds,dp,angle,braking,cross,valid in (
                (.40,30,45,0.,True,-1.,True),(.61,30,45,0.,True,-1.,False),
                (.40,30,9,0.,True,-1.,False),(.40,9,45,0.,True,-1.,False),
                (.40,30,45,1.5,True,-1.,False),(.40,30,45,0.,False,-1.,False),
                (.40,30,45,0.,True,1.,False)):
            with self.subTest(duration=elapsed,travel=ds,wheel=dp,yaw=angle,enabled=braking,cross=cross):
                h=PrecisionLine()
                h.unit=(0,1)
                h.race_active=True
                h.braking=braking
                h.limit=30.
                h.error=angle
                h.grip=.6
                h.cross_mm=cross
                h._observe_settling(elapsed,ds,0.,dp,45.)
                self.assertAlmostEqual(h.grip,.21 if valid else .6)

    def test_feed_tracks_measured_departure_and_retires_before_crossing(self):
        for sign in (-1,1):
            h=PrecisionLine()
            h.unit=(0,sign)
            h.velocity=50.
            h.along=20.
            h.cross_mm=1.2*sign
            self.assertGreater(sign*h._pair_feed(40,.6*sign,20*sign),0.)
            self.assertEqual(h._pair_feed(40,.6*sign,-20*sign),0.)
            h.grip=.6*sign
            h.side_rate=-20*sign
            h.cross_trim=18*sign
            h.along=140.
            self.assertEqual(h._pair_feed(60,.6*sign,h.side_rate),0.)
            h._advance_race(20,60)
            self.assertAlmostEqual(h.grip,.15*sign)
            self.assertLessEqual(abs(h.cross_trim),3)
            h.reset()
            self.assertEqual((h.grip,h.cross_trim,h.integral),(0.,0,0.))


class SensorSnapshot(unittest.TestCase):
    def test_monitor_uses_the_control_origin_when_rx_advances(self):
        from line_monitor import Monitor
        from test_ops50 import publish
        for angle,x,y in ((0,1200,-150),(90000,-150,-1200)):
            with self.subTest(heading=angle),fake_monotonic(FakeClock()) as c:
                r=realign(Rig(c,'W',heading=angle,peak=80))
                h=r.h=DistanceControl()
                r.tick()
                c.advance(.10)
                self.assertTrue(publish(r.b,5,x,y,angle+40))
                monitor=Monitor()
                monitor.update(r.b,r.m,r.keys,True,lambda *args:None,'加速',anchor=h.anchor)
                self.assertEqual(monitor.current['origin'],h.origin)
                self.assertEqual(monitor.current['vector'],h.vector)
                self.assertEqual(monitor.current['along'],12.)
                self.assertEqual(monitor.current['cross'],1.5)
                self.assertAlmostEqual(monitor.current['yaw'],.04)
                self.assertNotEqual(monitor.current['seq'],monitor.current['seq0'])
                h.reset()
                self.assertIsNone(h.anchor)

    def test_monitor_never_pairs_an_anchor_with_a_new_stream(self):
        from line_monitor import Monitor
        with fake_monotonic(FakeClock()) as c:
            r=realign(Rig(c,'D',peak=80))
            r.h=DistanceControl()
            r.tick()
            monitor=Monitor()
            _,row=r.h.anchor
            monitor.update(r.b,r.m,r.keys,True,lambda *args:None,'加速',anchor=(('old',),row))
            self.assertIsNone(monitor.overlay())

    def test_safety_boundary_rejects_wrong_output_even_if_controller_forgets(self):
        from race_session import RaceSession
        from types import SimpleNamespace as NS
        for case in ('ramp','cap','incomplete','float','reverse'):
            with self.subTest(test=case),fake_monotonic(FakeClock()) as c:
                r=realign(Rig(c,'W',peak=80))
                h=PrecisionLine()
                h.limit=32.
                for motor in r.m.values():
                    motor.position=0
                stage=RaceSession()
                stage.keys=frozenset(r.keys)
                stage.start=c()
                stage.origin=dict(ZERO)
                output=dict.fromkeys(ZERO,32)
                if case=='cap':
                    h.traction.cap=30
                if case=='ramp':
                    output['LF']=33
                if case=='incomplete':
                    output.pop('LF')
                if case=='float':
                    output['LF']=.1
                if case=='reverse':
                    output['LF']=-1
                with patch.object(h,'translate',return_value=output):
                    with self.assertRaisesRegex(ValueError,'轮组方向或限幅异常'):
                        stage.step(c(),r.keys,r.cfg,r.b,r.m,NS(update=lambda *a: r.goal),r.s,h,False)

    def test_motion_and_braking_use_one_immutable_pose(self):
        with fake_monotonic(FakeClock()) as t:
            r=realign(Rig(t,'W',peak=80))
            r.tick(0.)
            for i in range(1,11):
                r.tick(.1*i)
            b=r.b.ops_link
            old=b.read()
            # A queued pose can be older than one PC tick. Use the age of
            # the pose that was validated, even when the RX thread advances.
            seen=[]
            def read():
                seen.append(1)
                version,(sent,row)=old
                a=list(row)
                a[0]=(a[1]+65)&0xffffffff
                if len(seen)>1:
                    a[1]=(a[1]+20)&0xffffffff
                    a[2]=(a[2]+1)&65535
                return version,(sent,tuple(a))
            with patch.object(b,'read',side_effect=read):
                r.tick(1.,feed=False)
            self.assertIsNone(r.h.line_fault)
            self.assertEqual(len(seen),1)
            self.assertAlmostEqual(r.h.pose_age,.085,places=6)
            self.assertAlmostEqual(r.h.travel_pred,r.h.along+.085*(.65*r.h.v_inst+.35*r.h.velocity))

    def test_manual_origin_and_rolling_proof_share_pose(self):
        with fake_monotonic(FakeClock()) as t:
            r=realign(Rig(t,'D',peak=80))
            r.h=ManualLine()
            from test_ops50 import publish
            self.assertTrue(publish(r.b,0))
            link=r.b.ops_link
            with patch.object(link,'read',wraps=link.read) as read:
                out=r.h.manual(t(),r.keys,r.cfg,r.goal,r.goal,r.b,r.m,r.s,True)
            self.assertEqual(out,ZERO)
            self.assertFalse(r.h.line_fault)
            self.assertEqual(read.call_count,1)


if __name__=='__main__':
    unittest.main()
