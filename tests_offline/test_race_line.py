"""Race translation with measured timings, simulated plant, no serial devices."""
import math
import unittest
from collections import deque
import drive
from line_monitor import course
from race_line import RaceLine, MM_PER_RPM_S as K, LIMIT, ZERO, request_rpm
from test_line_assist import Rig,FakeClock,fake_monotonic,components,KEYS,actions


class Runner(RaceLine):
    def __init__(self,distance=800):
        super().__init__()
        self.test_distance=distance
    def control(self,*a):
        return self.translate(*a,distance=self.test_distance)


def realign(r,distance=800):
    r.cfg.strafe_rpm=80
    r.goal=drive.wheel_speeds(*drive.axes_from_actions(r.keys),request_rpm(r.keys),r.cfg)
    r.h=Runner(distance)
    return r


def simulate(key='W',distance=800,heading=179995,lag=.095,delay=.04,bias=0.,yaw_rate=0.,grip=1.,feedback=True):
    """Geometric and delay scenarios. Not a measured stopping distance."""
    with fake_monotonic(FakeClock()) as c:
        rig=realign(Rig(c,key,heading,LIMIT),distance)
        traj=drive.WheelTrajectory()
        s=e=yaw=0.
        received=deque([(0.,0.,0.)]*(1+round(delay/.02)),maxlen=1+round(delay/.02))
        old={w:0. for w in drive.WHEELS}
        f,l=course(rig.keys)
        log=[]
        released=None
        for j in range(850):
            plan=traj.update(rig.goal,c())
            target=rig.tick(*received[0],plan=plan)
            if not feedback:
                target=rig.u=({w:max(-round(rig.h.limit),min(v,round(rig.h.limit)))
                                     for w,v in plan.items()} if not rig.h.finished and not rig.h.line_fault
                                 else ZERO.copy())
            if rig.h.finished or rig.h.line_fault:
                if released is None:
                    released=j
                if target!=ZERO:raise AssertionError('restart')
            for w in old:
                old[w]+=(target[w]-old[w])*(1-math.exp(-.02/lag))
            applied=old.copy()
            for w in ('RF','LR'):
                applied[w]*=grip
            x,y,a=components(applied)
            v=(x*f+y*l)*K
            n=(y*f-x*l)*K
            phi=math.radians(yaw)
            s+=(v*math.cos(phi)-n*math.sin(phi))*.02
            e+=(v*math.sin(phi)+n*math.cos(phi)+bias*v)*.02
            yaw+=(a*K/197.5*180/math.pi+(yaw_rate if v>8 else 0.))*.02
            received.append((s,e,yaw))
            log.append((j*.02,s,e,yaw,dict(target),rig.h.phase,rig.h.cross_applied,v))
            if released is not None and j-released>=55:
                break
        return dict(key=key,distance=distance,s=round(s,3),e=round(e,3),yaw=round(yaw,3),
                    peak=round(max(abs(r[2]) for r in log),3),time=None if released is None else round(released*.02,2),
                    rpm=max(max(map(abs,r[4].values())) for r in log),v=round(max(r[7] for r in log),1),
                    fault=rig.h.line_fault,log=log)


class RaceTest(unittest.TestCase):
    def test_long_cruise_and_terminal_stop(self):
        for key in KEYS:
            for angle in (-179973,0,90000):
                with self.subTest(key=key,angle=angle):
                    a=simulate(key,heading=angle)
                    self.assertIsNone(a['fault'])
                    self.assertIsNotNone(a['time'])
                    self.assertEqual(a['rpm'],80 if key in ('W','S') else 72)
                    self.assertLess(abs(a['s']-800),15)
                    self.assertLess(a['peak'],1)
                    self.assertIn('进站制动',{r[5] for r in a['log']})
                    self.assertEqual(a['log'][-1][4],ZERO)

    def test_short_workstation_profile(self):
        for d in (150,300,659,1064,1693,1874):
            with self.subTest(d=d):
                a=simulate('W',d)
                self.assertIsNone(a['fault'])
                self.assertIsNotNone(a['time'])
                self.assertLessEqual(a['rpm'],80)
                if d==150:self.assertLess(a['rpm'],80)
                self.assertLess(abs(a['s']-d),15)

    def test_real_cross_track_and_direction(self):
        for k in KEYS:
            for sign in (1,-1):
                with self.subTest(k=k,sign=sign):
                    a=simulate(k,bias=sign*.045,yaw_rate=sign*.26)
                    self.assertIsNone(a['fault'])
                    self.assertLessEqual(a['rpm'],80)
                    self.assertIsNotNone(a['time'])
                    self.assertLess(a['peak'],14)
                    self.assertLess(abs(a['yaw']),1.5)
                    self.assertLess(abs(a['s']-800),18)
                    self.assertTrue(any(row[6]*sign>0 for row in a['log']))

    def test_fault_latched(self):
        for issue in ('overspeed','time','lost','drop','wrong','stale','switch','distance','backwards','bad config','yaw','jump','phase'):
            with self.subTest(issue=issue),fake_monotonic(FakeClock()) as c:
                r=realign(Rig(c,'W',peak=80))
                for j in range(20):r.tick(j*.8,0)
                self.assertFalse(r.h.line_fault)
                opts={}
                if issue=='overspeed':r.m[1].rpm=86;opts['wheel']=False
                if issue=='time':c.advance(.12)
                if issue=='lost':r.b.ops_link.accept('broken');opts['feed']=False
                if issue=='drop':r.m[2].speed_at=c()-.30;opts['wheel']=False
                if issue=='stale':r.m[1].position_sample=None;r.m[1].position_pair=(None,None);opts['wheel']=False
                if issue=='switch':r.keys=actions('S')
                if issue=='wrong':opts['plan']=dict(r.goal,LF=-80)
                if issue=='distance':r.h.test_distance=300
                if issue=='bad config':r.cfg.acc=11
                if issue=='phase':opts['plan']=dict(r.goal,RF=81)
                u=r.tick(120 if issue=='jump' else -10 if issue=='backwards' else 17,
                         0,4 if issue=='yaw' else 0,**opts)
                self.assertEqual(u,ZERO)
                self.assertTrue(r.h.line_fault)
                self.assertEqual(r.tick(18,0),ZERO)

    def test_diagonal_reserve(self):
        for key in ('WA','WD','SA','SD'):
            with self.subTest(key=key),fake_monotonic(FakeClock()) as c:
                r=realign(Rig(c,key,peak=80))
                self.assertEqual(max(map(abs,r.goal.values())),72)
                r.goal=drive.wheel_speeds(*drive.axes_from_actions(r.keys),80,r.cfg)
                self.assertEqual(r.tick(),ZERO)
                self.assertTrue(r.h.line_fault)
            with fake_monotonic(FakeClock()) as c:
                r=realign(Rig(c,key,peak=80))
                for i in range(10):r.tick(i)
                r.m[2].rpm=86
                self.assertEqual(r.tick(10,wheel=False),ZERO)
                self.assertEqual(r.h.line_fault,'轮速异常')

    def test_no_ground_motion_after_a_good_launch(self):
        for k in ('WA','SD','W','D'):
            with self.subTest(key=k), fake_monotonic(FakeClock()) as c:
                r=realign(Rig(c,k,peak=80))
                for i in range(41):
                    r.tick(.025*i*i)
                self.assertFalse(r.h.line_fault)
                for i in range(1,16):
                    u=r.tick(40.)
                    if r.h.line_fault:
                        break
                self.assertEqual(r.h.line_fault,'轮转与地面推进不符')
                self.assertEqual(u,ZERO)
                self.assertEqual(r.tick(44.),ZERO)

    def test_traction_limit_is_subtractive(self):
        from traction_control import TractionLimit
        for key in ('WA','WD','SD','SA','A','D'):
            with self.subTest(key=key),fake_monotonic(FakeClock()) as c:
                r=realign(Rig(c,key,peak=80))
                q=TractionLimit()
                targets=drive.motor_targets(r.goal,r.cfg)
                def sample(i,s,dt=50,brake=False):
                    for mid,m in r.m.items():
                        m.rpm=(60 if targets[mid]>0 else -60) if targets[mid] else 0
                        m.speed_at=c()
                    q.update(tick=(0xffffff10+i*50)&0xffffffff,dt=dt,s=s,e=0.,
                             unit=course(r.keys),motors=r.m,requested=r.goal,cfg=r.cfg,
                             peak=65,braking=brake)
                    c.advance(.05)
                for i in range(8):sample(i,10+2*i)
                self.assertLess(q.bound(65),65)
                self.assertEqual(q.bound(0),0)
                self.assertEqual(q.bound(10),10)
                self.assertEqual(q.interventions,1)
                prev=q.cap
                sample(7,24,0)
                sample(8,35,brake=True)
                self.assertEqual(q.cap,prev)
                for i in range(9,48):sample(i,35+(i-8)*12)
                self.assertEqual(q.bound(65),65)
                self.assertIsNone(q.cap)

    def test_new_cap_takes_effect_even_inside_coalescing_window(self):
        with fake_monotonic(FakeClock()) as c:
            r=realign(Rig(c,'WA',peak=80))
            for j in range(95):
                r.tick(j*2.7)
            if c()-r.h.last_issue>.001:r.tick(95*2.7)
            self.assertGreater(max(map(abs,r.u.values())),50)
            r.h.traction.cap=33.
            sent=r.tick(96*2.7,feed=False)
            self.assertFalse(r.h.line_fault)
            self.assertGreater(max(map(abs,sent.values())),0)
            self.assertLessEqual(max(map(abs,sent.values())),33)

    def test_settling_requires_four_stable_lateral_sweeps(self):
        for grip in (.55,-.55):
            with self.subTest(grip=grip):
                h=RaceLine()
                h.unit=(0,1)
                h.braking=True
                h.limit=50.
                h.grip=grip
                dp,dq=(80,39) if grip>0 else (39,80)
                for _ in range(3):h._observe_settling(.4,35,0,dp,dq)
                self.assertEqual(h._speed_scale(False),K)
                h._observe_settling(.4,35,0,dp,dq)
                self.assertTrue(h.adapted_braking)
                self.assertAlmostEqual(h._speed_scale(False),.74*K)
                self.assertEqual(h._finish_lead(),.06)
                h.limit=14.
                self.assertAlmostEqual(h._speed_scale(False),K)
                self.assertEqual(h._finish_lead(),.12)
                h._observe_settling(.4,70,0,dp,dq)
                self.assertEqual(h.settle_scale,1.)
                self.assertEqual(h._brake_floor(),4.)
                h.reset()
                self.assertFalse(h.adapted_braking or h.settle_history)

    def test_settling_never_increases_braking_limit(self):
        for rate in (4,6,8,10,14,22,32,48,52):
            h=RaceLine()
            h.unit=(0,-1)
            h.braking=h.adapted_braking=True
            h.settle_scale=.76
            h.limit=rate
            h.distance=800.
            h.velocity=20.
            self.assertLessEqual(h._motion(0,.02,.02,0,0),rate)
            h.cross_mm=7.
            self.assertEqual(h._speed_scale(False),K)
            self.assertEqual(h._brake_floor(),4.)

    def test_no_new_profile_on_variable_grip_or_heading_loss(self):
        for event in ('late','motion','head','unstable','wrong-sign','cruise'):
            h=RaceLine()
            h.unit=(0,1)
            h.braking=event!='cruise'
            h.grip=.55
            h.limit=48
            for j in range(12):
                h.cross_mm=8. if event=='motion' else 0.
                h.error=2. if event=='head' else 0.
                ds=48 if j%2 and event=='unstable' else 35
                h._observe_settling(.66 if event=='late' else .4,ds,0,
                                     -80 if event=='wrong-sign' else 80,39)
            self.assertFalse(h.adapted_braking)
            self.assertEqual(h.settle_scale,1.)

    def test_partly_moving_diagonal_must_not_spin_until_timeout(self):
        for key in ('WA','SD'):
            for gain in (.23,.37,.5):
                with self.subTest(key=key,gain=gain):
                    a=simulate(key,grip=gain)
                    self.assertEqual(a['fault'],'轮转与地面推进不符')
                    self.assertLess(a['time'],3.)
                    self.assertEqual(a['log'][-1][4],ZERO)
            a=simulate(key,grip=.96)
            self.assertIsNone(a['fault'])
            self.assertLess(abs(a['s']-800),15)

    def test_disagreement_stops(self):
        for key in ('WA','A','W'):
            with self.subTest(key=key),fake_monotonic(FakeClock()) as c:
                r=realign(Rig(c,key,peak=80))
                for j in range(90):
                    u=r.tick()
                    if r.h.line_fault:break
                self.assertEqual(r.h.line_fault,'轮转与地面推进不符')
                self.assertEqual(u,ZERO)

if __name__=='__main__':
    unittest.main()
