"""Recorded OPS axes and an isometric, per-run body view. No serial access."""
import math
import unittest
from test_ops50 import setup, publish
from test_keyboard_drive import gui_app, FakeClock, fake_monotonic
from test_linked_main import linked
from line_monitor import Monitor, world_vector, course
import ops_track as tr


class BodyFrame(unittest.TestCase):
    def test_recorded_ground_rotation_is_not_visual_straightening(self):
        # Operator's 22:49 recording, forward run 10.
        frame=tr.BodyFrame(-6645,6627,5274,2580,0)
        x,y=frame.xy(822.26,-4.97)
        self.assertAlmostEqual(x,10.751,places=3)
        self.assertAlmostEqual(y,891.496,places=3)
        self.assertAlmostEqual(math.hypot(x,y),math.hypot(888.71,71.24),places=7)

    def test_all_eight_directions_keep_real_lateral_error(self):
        from test_line_assist import KEYS, actions
        for k in KEYS:
            for heading in (-179975,0,92340,16507):
                f,l=course(actions(k))
                a,b=world_vector((f,l),heading)
                frame=tr.BodyFrame(100,200,heading,heading-500,100)
                x,y=frame.xy(1+800*a+13*b,2+800*b-13*a)
                self.assertAlmostEqual(x,-800*l-13*f)
                self.assertAlmostEqual(y,800*f-13*l)

    def test_display_cycles_three_axes_and_never_rewrites_trace(self):
        with linked() as (app,_,b,ctrl,c,held,writes,update):
            b.ops50=True
            b.ops_link=setup().ops_link
            app._reset_speed_profile()
            p=app.track
            p.swap=True
            for i in range(5):
                c.advance(.1)
                publish(b,5*i,round(i*866),-500*i,30000)
                app.lines.update(b,ctrl.motors,{'forward'},True,lambda *a:None,'闭环')
                p.guide=app.lines.overlay()
                p.update(b,True)
            before=list(p.trace.points)
            line=p.plot.coords(p.plot.find_withtag('target_line')[0])
            self.assertAlmostEqual(line[0],line[2])
            self.assertTrue(any('车头' in p.header.itemcget(i,'text') for i in p.header.find_all()))
            for title in ('网页','协议','车头'):
                p.exchange()
                p.update(b,True)
                self.assertTrue(any(title in p.header.itemcget(i,'text') for i in p.header.find_all()))
            self.assertEqual(before,list(p.trace.points))
            self.assertFalse(any(k.startswith('UNR') for k in writes))

    def test_wrap_skips_old_data_and_obeys_real_errors(self):
        p=tr.Point(1,2,60,10,10,2,-179.998,-179.999,1,2)
        f=tr.BodyFrame(100,200,179990,179990,0xfffffffe)
        shown=f.point(p)
        self.assertAlmostEqual(shown.raw_deg,.012)
        self.assertAlmostEqual(shown.heading_deg,.011)
        self.assertAlmostEqual(shown.x_mm,-9.,places=5)
        self.assertTrue(f.contains(p))
        self.assertFalse(f.contains(p._replace(tick_ms=0xffff0000)))


if __name__=='__main__':
    unittest.main()
