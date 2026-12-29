"""Operator-only line following. No device I/O. Synthetic inputs and mocked EN1."""
import math
import unittest
from types import SimpleNamespace as S

import drive
import line_assist as la
import line_monitor as lm
import heading_assist as ha
from wheel_sync import WheelSync, COUNTS_PER_RPM_S
from test_keyboard_drive import FakeClock, fake_monotonic
from test_ops50 import setup, publish
from test_keyboard_drive import feed_wheel
from test_linked_main import linked

KEYS=('W','S','A','D','WA','WD','SA','SD')
def actions(k):
    return {drive.KEY_ACTIONS[c.lower()] for c in k}


class Rig:
    """20 ms host driver. 100 ms snapshots, 200 ms four-wheel positions."""
    def __init__(self,c,k='A',heading=0,peak=12):
        self.c=c
        self.keys=actions(k)
        self.h0=heading
        self.cfg=drive.DriveConfig()
        self.goal=drive.wheel_speeds(*drive.axes_from_actions(self.keys),peak,self.cfg)
        self.vec=lm.world_vector(lm.course(self.keys),heading)
        self.b=setup()
        self.b.encoder_link.observed_still_mask=lambda _:15
        self.m={i:S(rpm=0,speed_at=c(),position_sample=(c(),0),target_rpm=0,
                    position_pair=(None,(c(),0)),recent_speed=()) for i in range(1,5)}
        self.h=la.LineAssist()
        self.s=WheelSync()
        self.i=-1
        self.positions=dict.fromkeys(self.goal,0.)
        self.u=la.ZERO.copy()

    def tick(self,along=0,cross=0,yaw=0, *,feed=True, stop=None, plan=None, wheel=True):
        self.i+=1
        if self.i:
            self.c.advance(.020)
        i=self.i
        if i%5==0 and feed:
            a,b=self.vec
            x=round((along*a+cross*b)*100)
            y=round((along*b-cross*a)*100)
            publish(self.b,i,x,y,ha.angle(self.h0+round(yaw*1000)))
        for w,mid in drive.WHEEL_ID.items():
            m=self.m[mid]
            m.target_rpm=self.u[w]*(-1 if self.cfg.reverse[w] else 1)
            self.positions[w]+=m.target_rpm*COUNTS_PER_RPM_S*.020
            if i%5==0 and wheel:
                m.speed_at=self.c()
                m.rpm=m.target_rpm
                m.recent_speed=((m.speed_at,m.target_rpm,m.rpm),)
            if i%10==0 and wheel:
                m.position_sample=(self.c(),round(self.positions[w]))
                m.position_pair=(m.position_pair[-1],m.position_sample)
        self.u=self.h.control(self.c(),self.keys,self.cfg,self.goal,self.goal if plan is None else plan,
                              self.b,self.m,self.s,i==0 if stop is None else stop)
        return self.u


def components(u):
    a,b,c,d=(u[w] for w in drive.WHEELS)
    return (a+b+c+d)/4,(-a+b+c-d)/4,(-a+b-c+d)/4


class TestFeedback(unittest.TestCase):
    def test_project_at_turns(self):
        for head,dx,dy in [(0,1,0),(90000,0,-1),(-90000,0,1),(180000,-1,0)]:
            x,y=lm.world_vector((1,0),head)
            self.assertAlmostEqual(x,dx)
            self.assertAlmostEqual(y,dy)
            x,y=lm.world_vector((0,1),head)
            self.assertAlmostEqual(x,dy)
            self.assertAlmostEqual(y,-dx)
        self.assertIsNone(lm.course(actions('WS')))
        self.assertIsNone(lm.course(actions('WE')))
        self.assertIsNone(lm.course(actions('WAD')))

    def test_both_cross_signs_all_directions_all_quadrants(self):
        for k in KEYS:
            for heading in (-179970,-90000,0,91305,179970):
                for direction in (-1,1):
                    with self.subTest(k=k,heading=heading,sign=direction),fake_monotonic(FakeClock()) as c:
                        r=Rig(c,k,heading)
                        f,l=lm.course(r.keys)
                        for j in range(71):
                            u=r.tick(j*.55,direction*j*.08)
                            self.assertFalse(r.h.line_fault)
                            self.assertNotIn('不同步',r.s.status())
                            for w,x in u.items():
                                if r.goal[w]:
                                    self.assertGreater(x*r.goal[w],0)
                                    self.assertLessEqual(abs(x),abs(r.goal[w]))
                                else:
                                    self.assertLessEqual(abs(x),2)
                                    if r.h.along<10:self.assertEqual(x,0)
                        vx,vy,omega=components(u)
                        self.assertGreater(vx*f+vy*l,0)
                        self.assertLess((vy*f-vx*l)*direction,0)
                        self.assertAlmostEqual(r.h.cross_mm,direction*5.6,delta=.02)
                        self.assertTrue(r.s.tracking)
                        self.assertGreaterEqual(r.s.samples,6)

    def test_yaw_damping_and_wrap(self):
        for keys in KEYS:
            for sign in [-1,1]:
                with fake_monotonic(FakeClock()) as c:
                    r=Rig(c,keys,179999*sign)
                    for j in range(50):
                        u=r.tick(j*.55,yaw=sign*j*.016)
                    self.assertFalse(r.h.line_fault)
                    self.assertLess(sign*components(u)[2],0)
                    self.assertEqual(r.h.cross_trim,0)

    def test_intentional_trim_is_not_a_lagging_wheel(self):
        with fake_monotonic(FakeClock()) as c:
            r=Rig(c,'D')
            for j in range(470):
                r.tick(j*.55,j*.15)
            self.assertFalse(r.h.line_fault)
            self.assertGreaterEqual(r.h.cross_trim,6)
            self.assertGreater(abs(abs(r.positions['LF'])-abs(r.positions['RF'])),45000)
            self.assertLess(r.s.span,850)
            self.assertEqual(r.u['LF'],r.u['RR'])
            self.assertEqual(r.u['LR'],r.u['RF'])

    def test_no_ramp_on_duplicate_or_old_fix(self):
        with fake_monotonic(FakeClock()) as c:
            r=Rig(c,'A')
            for i in range(36):r.tick(i*.35,i*.14)
            t=r.h.cross_trim
            self.assertGreater(t,0)
            for i in range(4):
                r.tick(99,99,feed=False)
                self.assertEqual(r.h.cross_trim,t)
            for i in range(7):r.tick(feed=False)
            self.assertTrue(r.h.line_fault)
            self.assertEqual(r.tick(20,1),la.ZERO)

    def test_disagreement_and_spikes_stop(self):
        with fake_monotonic(FakeClock()) as c:
            r=Rig(c,'WA')
            for i in range(55):
                u=r.tick(0,0)
                self.assertEqual(u['LF'],0)
            self.assertEqual(r.h.line_fault,'编码器与位移不符')
            self.assertEqual(u,la.ZERO)
        for why in ('位置跳变','航向跳变','轮速反馈延迟','轮速异常','数据中断'):
            with self.subTest(reason=why),fake_monotonic(FakeClock()) as c:
                r=Rig(c)
                for i in range(5):r.tick()
                if why=='轮速异常':
                    r.m[1].rpm=26
                    r.m[1].speed_at=c()
                if why=='数据中断':
                    r.b.ops_link.accept('invalid')
                if why=='轮速反馈延迟':
                    r.m[3].speed_at=c()-.3
                u=r.tick(38 if why=='位置跳变' else 1,0,3.5 if why=='航向跳变' else 0,wheel=False)
                self.assertEqual(why,r.h.line_fault)
                self.assertEqual(u,la.ZERO)

    def test_no_trim_on_turn_or_unqualified_config(self):
        for k in ['Q','E','WQ','DSE','WS','WAD']:
            cfg=drive.DriveConfig()
            goal=drive.wheel_speeds(*drive.axes_from_actions(actions(k)),12,cfg)
            self.assertFalse(la.supported(cfg,actions(k),goal))
        with fake_monotonic(FakeClock()) as c:
            r=Rig(c,'A',0,20)
            self.assertFalse(la.supported(r.cfg,r.keys,r.goal))
            r=Rig(c,'A')
            r.cfg.strafe_swap=True
            self.assertFalse(la.supported(r.cfg,r.keys,r.goal))
            r.cfg.strafe_swap=False
            r.cfg.strafe_a_pct=4
            self.assertFalse(la.supported(r.cfg,r.keys,r.goal))

    def test_remote_line_to_release_and_loss(self):
        for k in ('D','W','WA'):
            with self.subTest(key=k), linked() as (app, panel, b, ctrl, c, held, writes, update):
                b.ops50=True
                b.ops_link=setup().ops_link
                b.ops_trip=False
                app._reset_speed_profile()
                publish(b,0)
                app.toggle_arm()
                self.assertTrue(app.armed)
                self.assertEqual(app.speed_profile,'fine')
                app.active=actions(k)
                f,l=lm.course(app.active)
                pos=dict.fromkeys(ctrl.motors,0.)
                for i in range(1,91):
                    if i%5==0:
                        publish(b,i,round((f*.58-l*.11)*i*100),round((-l*.58-f*.11)*i*100))
                    # A single set of timestamped samples after the EN1 exchange.
                    update(.02)
                    for mid,m in ctrl.motors.items():
                        pos[mid]+=m.target_rpm*COUNTS_PER_RPM_S*.020
                        feed_wheel(ctrl,mid,rpm=m.target_rpm,position=round(pos[mid]))
                    app._drive()
                    self.assertTrue(app.armed, (i,list(app._log_queue)))
                    app.lines.update(b,ctrl.motors,app.active,app.armed,lambda *args:None,
                                     app._line_mode(),app.heading.cross_applied)
                self.assertEqual(app.heading.phase,'闭环')
                self.assertGreater(app.heading.cross_applied,0)
                app.track.guide=app.lines.overlay()
                app.track.trace.fast=app.track.swap=True
                app.track.update(b,True)
                app._show_line()
                self.assertTrue(app.track.plot.find_withtag('target_line'))
                self.assertTrue(app.track.plot.find_withtag('normal_error'))
                self.assertIn(k,app.line_label.cget('text'))
                if k=='WA':
                    self.assertNotEqual(app.speeds['LF'],0)
                    app.active=set()
                    app._drive()
                    self.assertFalse(any(app.sent.values()))
                    self.assertIsNone(app.heading.ref)
                elif k=='D':
                    app.active=actions('A')
                    step=app.speeds.copy()
                    app._drive()
                    self.assertEqual(app.speeds,step)
                    self.assertFalse(app.heading.cross_trim)
                b.ops_link.accept('OP2,invalid')
                app._drive()
                self.assertFalse(app.armed)
                self.assertFalse(any(app.sent.values()))

    def test_coast_and_monitor(self):
        with fake_monotonic(FakeClock()) as c:
            r=Rig(c,'A',90000)
            events=[]
            v=lm.Monitor()
            def log(k,d):
                events.append((k,d))
            for i in range(81):
                go=i<=30
                r.tick(min(40,i)*.40,min(40,i)*.06,plan=r.goal if go else la.ZERO)
                v.update(r.b,r.m,r.keys if go else set(),True,log,'闭环',r.h.cross_applied)
            self.assertEqual([k for k,d in events].count('line_end'),1)
            self.assertEqual(v.last['phase'],'停稳')
            self.assertEqual(v.last['along'],16)
            self.assertAlmostEqual(v.last['cross'],2.4)
            self.assertGreater(v.last['along'],v.last['at_release'][0])
            self.assertEqual(v.overlay()[1],'停稳')
            v.clear()
            self.assertIsNone(v.overlay())


if __name__=='__main__':
    unittest.main()
