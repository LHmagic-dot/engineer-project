"""Exercise the production wheel corrector against signed encoder traces."""
import itertools
import unittest
from types import SimpleNamespace
import drive
from wheel_sync import WheelSync

ACTIONS = ('forward','back','left','right','ccw','cw')


def targets(action, speed, cfg):
    return drive.wheel_speeds(*drive.axes_from_actions({action}),speed,cfg)


def sample(positions, speed, at, skew=.003):
    return {i: SimpleNamespace(position_sample=(at-skew*(4-i),round(positions[i])),
                               rpm=round(speed[i])) for i in range(1,5)}


def run(action,limit,gains,delay,active,seconds=4.0,skew=.002):
    # Intentional gain error, a delayed first-order actuator, one 0x36 set
    # every 200 ms, 100 Hz plant. No claim about floor slip or real heading.
    cfg=drive.DriveConfig();cfg.max_rpm=120;cfg.strafe_rpm=80;cfg.rot_ratio=1.0
    u=targets(action,limit,cfg)
    plan=drive.WheelTrajectory()
    assist=WheelSync()
    p=dict.fromkeys(gains,0.);v=p.copy()
    pending=[p.copy() for _ in range(delay+1)]
    feed=sample(p,v,0)
    trim=0;events=0
    for k in range(round(seconds*100)):
        t=k/100
        if k%20==0:
            feed=sample(p,v,t,skew)
        if not k%4:
            shaped=plan.update(u,t)
            result=assist.apply(t,{action},cfg,u,shaped,feed,k==0)
            assert not assist.fault
            for w in drive.WHEELS:
                assert result[w]*shaped[w]>=0 and abs(result[w])<=abs(shaped[w])
                assert abs(result[w]-shaped[w])<=5
            output=drive.motor_targets(result if active else shaped,cfg)
            trim=max(trim,max(assist.reduction.values()))
            events+=int(result!=shaped)
        pending.append(output)
        command=pending.pop(0)
        for i in gains:
            v[i]+=(command[i]*gains[i]-v[i])*.095
            p[i]+=v[i]*65536/6000
    span=max(map(abs,p.values()))-min(map(abs,p.values()))
    return round(span),trim,events


class SyncTest(unittest.TestCase):
    def setUp(self):
        self.s=WheelSync()
        self.cfg=drive.DriveConfig()
        self.u=targets('forward',20,self.cfg)
        self.v=drive.motor_targets(self.u,self.cfg)
        self.p=dict.fromkeys(self.v,0.)
        self.s.apply(0,{'forward'},self.cfg,self.u,self.u,sample(self.p,self.v,0),True)

    def test_leader_only_once_per_batch_and_no_stale_carry(self):
        self.p={1:5000,2:7600,3:-5000,4:-5000}
        f=sample(self.p,self.v,.4)
        for t in [.4,.44,.48]:
            out=self.s.apply(t,{'forward'},self.cfg,self.u,self.u,f,False)
            self.assertEqual(out,dict(self.u,LF=19))
        other=targets('right',20,self.cfg)
        for action in ('right','forward'):
            u=other if action=='right' else self.u
            self.assertEqual(self.s.apply(.52,{action},self.cfg,u,u,f,False),u)
            self.assertFalse(any(self.s.reduction.values()))
        self.assertFalse(self.s.fault)

    def test_trim_expires_when_positions_remain_individually_fresh_but_skewed(self):
        p={1:5000,2:7600,3:-5000,4:-5000}
        out=self.s.apply(.4,{'forward'},self.cfg,self.u,self.u,sample(p,self.v,.4),False)
        self.assertEqual(out['LF'],19)
        for now in (.6,.8):
            out=self.s.apply(now,{'forward'},self.cfg,self.u,self.u,sample(p,self.v,now,.02),False)
        self.assertEqual(out,self.u)
        self.assertFalse(any(self.s.reduction.values()))
        # Re-synchronization in flight must not introduce a moving origin.
        out=self.s.apply(1.,{'forward'},self.cfg,self.u,self.u,sample(p,self.v,1.),False)
        self.assertEqual(out,self.u)
        self.assertFalse(self.s.fault)

    def test_noise_incomplete_and_malformed_motion(self):
        self.p={1:5000,2:5070,3:-5000,4:-5000}
        self.assertEqual(self.s.apply(.4,{'forward'},self.cfg,self.u,self.u,sample(self.p,self.v,.4),False),self.u)
        self.p[1]+=1000
        for skew in [.04,.07]:
            self.assertEqual(self.s.apply(.6,{'forward'},self.cfg,self.u,self.u,sample(self.p,self.v,.6,skew),False),self.u)
        self.p[1]=9999999
        out=self.s.apply(.6,{'forward'},self.cfg,self.u,self.u,sample(self.p,self.v,.6),False)
        self.assertFalse(any(out.values()))
        self.assertTrue(self.s.fault)

    def test_no_sync_for_unequal_trim_mix_or_rolling_start(self):
        for stopped,actions,u in ((False,{'forward'},self.u),(True,{'forward','left'},self.u),
                                   (True,{'forward'},dict(self.u,LR=16))):
            self.s.reset()
            self.s.apply(0,actions,self.cfg,u,u,sample(self.p,self.v,0),stopped)
            f=sample({1:5000,2:8500,3:-5000,4:-5000},self.v,.4)
            self.assertEqual(self.s.apply(.4,actions,self.cfg,u,u,f,False),u)
            self.assertFalse(any(self.s.reduction.values()))

    def test_low_speed_resolution_and_single_wheel_stall(self):
        self.assertEqual(run('ccw',5,{1:1.,2:.96,3:1.,4:1.},2,True)[1:],(0,0))
        for k in range(1,7):
            pos={1:0,2:k*2700,3:-k*2500,4:-k*2500}
            out=self.s.apply(.2*k,{'forward'},self.cfg,self.u,self.u,sample(pos,self.v,.2*k),False)
        self.assertTrue(self.s.fault)
        self.assertFalse(any(out.values()))

    def test_biased_and_matched_wheels(self):
        equal=dict.fromkeys(range(1,5),1.)
        for action,limit in itertools.product(ACTIONS,(8,20,80,120)):
            self.assertEqual(run(action,limit,equal,2,True),(0,0,0))
            for weak in range(1,5):
                g=equal.copy();g[weak]=.96
                old=run(action,limit,g,5,False)[0]
                new,peak,n=run(action,limit,g,5,True)
                self.assertLess(new,old*.75,(action,limit,weak,new,old))
                self.assertGreater(n,0)
                self.assertLessEqual(peak,max(1,limit//8))


if __name__=='__main__':unittest.main()
