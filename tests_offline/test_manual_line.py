"""Actual EN1 keyboard path, simulated wheel replies and OPS only."""
import unittest

import drive
import ops_display
from race_line import MM_PER_RPM_S, ZERO
from manual_line import ManualLine
from test_race_line import realign
from wheel_sync import COUNTS_PER_RPM_S
from test_encoder_manual import en
from test_keyboard_drive import feed_wheel, feed_speed
from test_line_assist import actions,components,KEYS,FakeClock,fake_monotonic,Rig
from test_linked_main import linked
from test_race_session import publish


def start(ctx,profile='original'):
    a,p,b,c,t,held,writes,update=ctx
    b.ops50=True
    b.ops_link=ops_display.OpsLink(True)
    a.cfg.max_rpm=120
    a.cfg.gears=[120,80,120]
    a.cfg.strafe_rpm=80
    a.var_strafe.set(80)
    a._reset_speed_profile()
    publish(b,0)
    a.profile_buttons[profile].invoke()
    a.toggle_arm()
    assert a.speed_profile==profile and a.armed, list(a._log_queue)[-4:]


class Probe(ManualLine):
    control=ManualLine.manual


class Manual(unittest.TestCase):
    def test_bad_feedback_holds_zero_through_recovery(self):
        for case in ('pose','rpm','encoder','period','speed','keys'):
            with self.subTest(case=case),fake_monotonic(FakeClock()) as c:
                r=realign(Rig(c,'W',0,80))
                r.h=Probe()
                for i in range(16):r.tick(i*.25)
                self.assertTrue(any(r.u.values()))
                if case=='pose':
                    for i in range(10):r.tick(4,feed=False)
                elif case=='rpm':
                    r.m[1].speed_at=c()-.25
                    r.tick(4)
                elif case=='encoder':
                    r.m[4].position_sample=None
                    r.m[4].position_pair=(None,None)
                    r.tick(4)
                elif case=='period':
                    c.advance(.09)
                    r.tick(4)
                elif case=='speed':
                    r.m[4].rpm=-86
                    r.tick(4)
                elif case=='keys':
                    r.keys=actions('S')
                    r.tick(4)
                self.assertTrue(r.h.line_fault)
                self.assertEqual(r.u,ZERO)
                for j in range(20):self.assertEqual(r.tick(4),ZERO)

    def test_aligned_coast_requires_signed_complete_encoder_delta(self):
        for cmd in KEYS:
            with self.subTest(cmd=cmd),fake_monotonic(FakeClock()) as c:
                r=realign(Rig(c,cmd,0,80))
                r.h=Probe()
                self.assertEqual(r.tick(stop=False),ZERO)
                for i in range(1,11):
                    r.u={w:(8 if v>0 else -8 if v<0 else 0) for w,v in r.goal.items()}
                    if i==10:
                        w=next(w for w in r.goal if r.goal[w])
                        r.positions[w]*=-2
                    self.assertEqual(r.tick(i*.5,stop=False),ZERO)
                self.assertFalse(r.h.rolling)
                self.assertTrue(r.h.waiting)

    def test_aligned_coast_allows_consistent_sweeps(self):
        for cmd in KEYS:
            with self.subTest(cmd=cmd),fake_monotonic(FakeClock()) as c:
                r=realign(Rig(c,cmd,0,80))
                r.h=Probe()
                self.assertEqual(r.tick(stop=False),ZERO)
                for i in range(1,11):
                    r.u={w:(8 if v>0 else -8 if v<0 else 0) for w,v in r.goal.items()}
                    self.assertEqual(r.tick(i*.5,stop=False),ZERO)
                self.assertTrue(r.h.rolling)
                self.assertTrue(r.h.tracking)
                self.assertTrue(any(r.tick(5.5).values()))

    def test_continuous_sliding_never_restarts(self):
        with fake_monotonic(FakeClock()) as c:
            r=realign(Rig(c,'D',0,72))
            r.h=Probe()
            for i in range(94):
                self.assertEqual(r.tick(0,i*.8,stop=False),ZERO)
            self.assertEqual(r.h.line_fault,'换向未确认停稳')
            self.assertEqual(r.tick(0,75,stop=True),ZERO)

    def test_operator_profile_all_directions_no_fixed_stop(self):
        for command in KEYS:
            with self.subTest(key=command),linked() as ctx:
                a,p,b,c,t,held,writes,update=ctx
                start(ctx)
                self.assertEqual(a.gear,1)
                a.active=actions(command)
                pos=dict.fromkeys(c.motors,0.)
                x=y=0.
                peak=0
                used=False
                for i in range(1,282):
                    t.advance(.02)
                    for mid,rpm in a.sent.items():
                        pos[mid]+=rpm*COUNTS_PER_RPM_S*.02
                    if i%5==0:
                        publish(b,i,False,round(x*100),round(y*100))
                        b.encoder_link.accept(en(b.encoder_link,round(t()*1000)))
                        b.mechanism_status=(t(),b.mechanism_status[1])
                        p.tick()
                        for mid,rpm in a.sent.items():
                            feed_wheel(c,mid,rpm=rpm,position=round(pos[mid]))
                        c._speed_plan(t())
                    a._drive(t())
                    self.assertTrue(a.armed,(i,list(a._log_queue)[-4:]))
                    peak=max(peak,max(map(abs,a.sent.values())))
                    used|=bool(a.heading.cross_applied)
                    f,l,_=components(a.speeds)
                    x+=(f+.025*l)*MM_PER_RPM_S*.02
                    y-=(l-.025*f)*MM_PER_RPM_S*.02
                self.assertTrue(a.heading.tracking)
                self.assertTrue(a.heading.telemetry()['manual'])
                self.assertTrue(used)
                self.assertGreater(a.heading.along,850)
                self.assertLess(abs(a.heading.cross_mm),6)
                self.assertEqual(peak,80 if command in ('W','S') else 72)
                a.active.clear()
                a._drive(t())
                self.assertFalse(any(a.sent.values()))
                self.assertFalse(a.heading.engaged)
                self.assertFalse(a.sync.tracking)

    def test_held_key_reattaches_when_zero_estimate_is_not_updating(self):
        for profile in ('original','linked'):
            with self.subTest(profile=profile),linked() as ctx:
                a,p,b,c,t,held,writes,update=ctx
                start(ctx,profile)
                a._last_motion=t()
                a.active=actions('W')
                for i in range(1,32):
                    if i%5==0:publish(b,i,False)
                    update(.02)
                    a._drive(t())
                    self.assertTrue(a.armed,list(a._log_queue)[-4:])
                self.assertTrue(a.heading.tracking)
                self.assertTrue(any(a.sent.values()))
                a.active=actions('WE')
                a._drive(t())
                self.assertFalse(a.heading.engaged)
                self.assertEqual(a.heading.cross_applied,0)

    def test_transient_overspeed_must_lock_even_before_next_scan(self):
        with linked() as ctx:
            a,p,b,c,t,held,writes,update=ctx
            start(ctx)
            a.active=actions('D')
            a._drive(t())
            t.advance(.02)
            feed_speed(c,3,-86)
            feed_speed(c,3,-68)
            a._drive(t())
            self.assertFalse(a.armed)
            self.assertFalse(any(a.sent.values()))
            self.assertEqual({i for i,f in b.frames if f[0]==0xfe},{1,2,3,4})

    def test_bias_deadline_neutral_and_no_restart_on_held_key(self):
        with linked() as ctx:
            a,p,b,c,t,held,writes,update=ctx
            start(ctx)
            a.active=actions('W')
            for i in range(1,18):
                if i%5==0:publish(b,i,False)
                update(.02)
                a._drive(t())
            self.assertTrue(any(a.sent.values()))
            a.lines.zero_age=52.
            a._drive(t())
            self.assertFalse(any(a.sent.values()))
            self.assertTrue(a.armed)
            self.assertTrue(a._bias_hold)
            a.lines.zero_age=0.
            publish(b,18,True)
            for _ in range(6):
                update(.02)
                a._drive(t())
                self.assertFalse(any(a.sent.values()))
            a.active.clear()
            a._drive(t())
            self.assertFalse(a._bias_hold)
            self.assertFalse(a.heading.tracking)

    def test_neutral_until_turn_residual_is_gone(self):
        with linked() as ctx:
            a,p,b,c,t,held,writes,update=ctx
            start(ctx)
            a.active=actions('D')
            a._last_motion=t()
            for i in range(1,37):
                if i%5==0:publish(b,i,False,20*min(i,10),0)
                update(.02)
                if i<=10:
                    for mid in c.motors:feed_speed(c,mid,18 if mid in (1,2) else -18)
                a._drive(t())
                if i<17:self.assertFalse(any(a.sent.values()))
                self.assertTrue(a.armed,list(a._log_queue)[-4:])
            self.assertTrue(a.heading.tracking)
            self.assertEqual(a.heading.origin[0],200)
            self.assertTrue(any(a.sent.values()))
            self.assertAlmostEqual(a.heading.cross_mm,0.)

    def test_keep_original_user_gears_and_rotation(self):
        with linked() as ctx:
            a,p,b,c,t,held,writes,update=ctx
            start(ctx)
            a.active=actions('D')
            self.assertEqual([a._gear_rpm(j) for j in range(3)],[120,72,120])
            a.active=actions('WE')
            self.assertEqual(a._gear_rpm(1,turn=True),80)
            self.assertEqual(a.cfg.gears,[120,80,120])


if __name__=='__main__':
    unittest.main()
