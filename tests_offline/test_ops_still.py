"""Startup and brake-tail rest estimates. Synthetic input, no hardware access."""
import unittest
from test_linked_main import linked
from test_keyboard_drive import feed_speed
from test_line_assist import Rig, FakeClock, fake_monotonic
from test_race_session import publish
from ops_display import OpsLink, standstill_label
from ops_still import GroundWindow
from line_monitor import Monitor


class ProofTest(unittest.TestCase):
    def test_ticks_wrap_and_repeats_do_not_count(self):
        w=GroundWindow(400)
        with fake_monotonic(FakeClock()) as clock:
            r=Rig(clock,'W',179980)
            for i in range(21):
                r.tick(0,.07*(-1)**i,.04*(-1)**(i//5))
                for _ in range(3):
                    w.add(r.b.ops_link.read()[1][1])
                self.assertEqual(w.still(),i==20)
            self.assertEqual(len(w.poses),5)
            for _ in range(5):r.tick(1.2)
            w.add(r.b.ops_link.read()[1][1])
            self.assertFalse(w.still())

    def test_coast_rolling_ground_cannot_be_called_stopped(self):
        with fake_monotonic(FakeClock()) as clock:
            r=Rig(clock,'D')
            monitor=Monitor()
            for i in range(80):
                r.tick(i*.3,0.,plan=dict.fromkeys(r.goal,0))
                monitor.update(r.b,r.m,r.keys if i<5 else set(),True,lambda *a:None,'监测')
            self.assertIsNone(monitor.last)
            self.assertEqual(monitor.current['phase'],'制动')
            for i in range(25):
                r.tick(24,0.,plan=dict.fromkeys(r.goal,0))
                monitor.update(r.b,r.m,set(),True,lambda *a:None,'监测')
            self.assertEqual(monitor.last['phase'],'停稳')

    def test_preflight_rejects_disturbed_or_too_short_window(self):
        for event in ('ground','wheel','first','expired','ready'):
            with self.subTest(event=event),linked('01') as ctx:
                app,p,b,c,t,held,writes,update=ctx
                b.ops50=True
                b.ops_link=OpsLink(True)
                app._reset_speed_profile()
                for i in range(1 if event=='first' else 9):
                    publish(b,4*i,x=160 if event=='ground' and i==6 else 0)
                    if event=='wheel' and i==6:
                        feed_speed(c,2,-2)
                    update(.08,vp=1,sr=1)
                    app.unlock.track_rest(t())
                if event=='expired':
                    t.advance(.2)
                app.toggle_arm()
                self.assertEqual('UNR3C\r' in writes,event=='ready')
                self.assertFalse(app.armed)
                self.assertFalse(any(f[0] in (0xF3,0xF6) for _,f in b.frames))

    def test_ops_stale_and_bias_are_separate(self):
        from test_ops_heading import packet,values
        with linked('01') as ctx:
            app,p,b,c,t,held,writes,update=ctx
            b.ops50=True
            b.ops_link=OpsLink(True)
            app._reset_speed_profile()
            a=values(0,0)
            a[13]=0
            b.ops_link.accept(packet(b.ops_link.request(),a))
            self.assertIn('估计零偏',standstill_label(b)[0])
            self.assertIn('未测',app.supply_label.cget('text'))
            t.advance(.186)
            self.assertIn('等待连续',standstill_label(b)[0])
            self.assertNotIn('UNR3C\r',writes)


if __name__=='__main__':
    unittest.main()
