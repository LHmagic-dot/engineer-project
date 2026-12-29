"""50 Hz OPS data on EN1. All serial devices are mocked."""
import unittest, time
from types import SimpleNamespace as S
from test_ops_heading import packet,values,plan
from test_keyboard_drive import fake_monotonic, FakeClock
import ops_display,ops_guard,heading_assist as ha,drive,x42s

def setup():
    return S(ops50=True,alive=True,ops_v2=False,encoder_v1=True,ops_link=ops_display.OpsLink(True),
             encoder_link=S(check=lambda **k:(None,42)))

def publish(b,i,x=0,y=0,yaw=0):
    row=values(i,yaw)
    row[0]=row[1]=(0xffffff80+i*20)&0xffffffff
    row[2]=(65530+i)&65535
    row[3:5]=x,y
    return b.ops_link.accept(packet(b.ops_link.request(),row))

class Fused(unittest.TestCase):
    def test_decimation_wrap_and_loss(self):
        with fake_monotonic(FakeClock()) as c:
            b=setup();publish(b,0);guard=ops_guard.DriveBinding()
            self.assertIsNone(guard.begin(b))
            for i in (5,10,16,20):
                c.advance(.1);publish(b,i)
                self.assertIsNone(guard.check(b))
            c.advance(.2);self.assertTrue(guard.check(b))
            publish(b,30);self.assertTrue(guard.check(b))

    def test_crc_no_automatic_rearm(self):
        b=setup();publish(b,0);guard=ops_guard.DriveBinding()
        self.assertIsNone(guard.begin(b))
        self.assertIsNone(b.ops_link.accept('OP2,bad'))
        publish(b,5);self.assertTrue(guard.check(b))
        self.assertTrue(guard.check(b))

    def test_rate(self):
        self.assertTrue(ops_display.cadence(5,100,True))
        for n,t in [(1,100),(5,110),(11,220),(2,0),(0,20)]:
            self.assertFalse(ops_display.cadence(n,t,True))
        self.assertFalse(ops_display.cadence(1,20,False))

    def test_live_track_and_axis_mapping(self):
        import ops_track
        with fake_monotonic(FakeClock()) as c:
            b=setup();trace=ops_track.Trace()
            for i in (0,5,10):
                publish(b,i,312,-432);trace.sample(b);c.advance(.099)
            p=trace.points[-1]
            self.assertEqual(p.xy(True),(-4.32,3.12))
            self.assertEqual(p.xy(False),(3.12,-4.32))
            self.assertTrue(ops_track.follows(trace.points[-2],p))
            self.assertEqual(trace.part,1)
            c.advance(.10);trace.sample(b);self.assertFalse(trace.live)
            publish(b,20);trace.sample(b);self.assertEqual(trace.part,2)

    def test_no_trim_from_duplicate_or_moving_start(self):
        with fake_monotonic(FakeClock()) as c:
            b=setup();g=plan(drive.DriveConfig(),'right',12)
            h=ha.HeadingAssist()
            for i in (0,5,10,15):
                publish(b,i,200 if i==15 else 0,300 if i==15 else 0)
                for k in range(5):
                    self.assertEqual(g,h.apply(c(),{'right'},drive.DriveConfig(),g,g,b,i==0))
                    c.advance(.02)
            self.assertEqual(h.cross_count,1)
            h.reset()
            self.assertEqual(g,h.apply(c(),{'right'},drive.DriveConfig(),g,g,b,False))
            self.assertEqual(h.reason,'待四轮静止')

    def test_limits(self):
        for action,sign in [('left',-1),('right',1)]:
            for enabled in [False,True]:
                with fake_monotonic(FakeClock()) as c:
                    b=setup()
                    cfg=drive.DriveConfig();h=ha.HeadingAssist();goal=plan(cfg,action,12)
                    for n in range(9):
                        publish(b,n*5,sign*80*n if enabled else 0,sign*200*n)
                        u=h.apply(c(),{action},cfg,goal,goal,b,n==0)
                        self.assertIsNone(h.reason)
                        self.assertTrue(all(0<u[w]*goal[w] and 0<=abs(goal[w])-abs(u[w])<=2 for w in u))
                        if n>=4 and enabled:
                            self.assertEqual(sum(u.values()),0)
                            self.assertEqual(set(map(abs,u.values())),{10})
                        if not enabled:self.assertEqual(u,goal)
                        c.advance(.1)
                    self.assertEqual(h.apply(c(),set(),cfg,goal,dict.fromkeys(goal,0),b,False),dict.fromkeys(goal,0))
                    h.reset();self.assertEqual(h.cross_applied,0)

    def test_yaw_damping(self):
        with fake_monotonic(FakeClock()) as c:
            b=setup();cfg=drive.DriveConfig();h=ha.HeadingAssist();g=plan(cfg,'forward',12)
            for n in range(6):
                publish(b,n*5,yaw=n*130)
                u=h.apply(c(),{'forward'},cfg,g,g,b,n==0)
                c.advance(.1)
            self.assertLess(u['RF'],u['LF'])
            self.assertFalse(h.cross_allowed)

    def test_refuse_old_en1_before_opening_can(self):
        b=x42s.SlcanBridge.__new__(x42s.SlcanBridge)
        lines=[];b._write=lines.append
        def command(cmd,*a,**kw):
            lines.append(cmd)
            return 'V1013' if cmd=='V' else 'LENC1G'
        b._command=command
        with self.assertRaises(x42s.BridgeError):b.open_channel(require_fused=True)
        self.assertNotIn('O',lines)

if __name__=='__main__':unittest.main()
