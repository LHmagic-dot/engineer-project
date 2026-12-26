"""OPS interlock, view, CSV and simulation tests. No hardware is opened."""
import math
from pathlib import Path
from types import SimpleNamespace
import tempfile
import time
import unittest

import ops_display
import ops_guard
import ops_track
import x42s
from test_keyboard_drive import FakeClock, fake_monotonic, feed_healthy, gui_app, make_ctrl, ZERO
from test_ops_heading import bridge, packet, publish, values


def prepare(app):
    br, ctrl = make_ctrl()
    app.bridge, app.ctrl = br, ctrl
    br.ops_link = ops_display.OpsLink()
    br.ops_v2 = True
    feed_healthy(ctrl)
    publish(br, 0)
    return br, ctrl


def stopped(br):
    return {mid for mid,frame in br.frames if frame == x42s.FRAME_STOP}


class BindTests(unittest.TestCase):
    def test_reject_op1_before_can(self):
        b = x42s.SlcanBridge.__new__(x42s.SlcanBridge)
        cmds = []
        b._write = cmds.append
        def answer(cmd, *args, **kw):
            cmds.append(cmd)
            return {'V':'V1013', 'L?':'L LEGACY_DISABLED OPS_USE_P?'}[cmd]
        b._command = answer
        b._channel_started = False
        with self.assertRaises(x42s.BridgeError):
            b.open_channel(require_ops=True)
        self.assertEqual(cmds, ['\r\r','V','L?'])
        self.assertFalse(b._channel_started)

    def test_guarded_firmware_negotiated_before_and_after_can(self):
        for first,second in [('LOPS2','LOPS2'),('LOPS2G','LOPS2'),('LOPS2G','LOPS2G')]:
            b=x42s.SlcanBridge.__new__(x42s.SlcanBridge)
            b._write=lambda data:None
            calls=[]
            replies=iter((first,second))
            b.errors=0
            def answer(cmd,*a,**kw):
                calls.append(cmd)
                return next(replies) if cmd=='L?' else 'V1013' if cmd=='V' else ''
            b._command=answer
            if first==second=='LOPS2G':
                b.open_channel(require_ops=True)
                self.assertTrue(b.ops_v2)
            else:
                with self.assertRaises(x42s.BridgeError):
                    b.open_channel(require_ops=True)
            if first=='LOPS2':
                self.assertNotIn('O',calls)
            else:
                self.assertEqual(calls,['V','L?','C','S6','O','L?'])

    def test_no_legacy_no_data_and_no_zero(self):
        with gui_app(FakeClock()) as app:
            br,ctrl = prepare(app)
            for kind in ('unsupported','invalid','uncalibrated','idle','moving','trip'):
                br.ops_v2 = kind!='unsupported'
                br.ops_trip = kind=='trip'
                br.ops_link = ops_display.OpsLink()
                overrides = {'invalid':{'12':0},'uncalibrated':{'13':0},
                             'idle':{'14':1},'moving':{'14':0}}
                publish(br,0,0,overrides.get(kind,{}))
                feed_healthy(ctrl,status_m=0)
                br.clear()
                app.toggle_arm()
                app.enable_all()
                app.test_one('LF')
                self.assertFalse(app.armed or app.test_wheel,kind)
                self.assertFalse(br.frames,kind)

    def test_late_or_moving_wheel_after_ops_rest_proof(self):
        clock=FakeClock()
        with gui_app(clock) as app:
            br,ctrl = prepare(app)
            for speed,age in ((1,0),(-1,0),(0,.241)):
                feed_healthy(ctrl,wheels=[2],rpm=speed)
                ctrl.motors[2].speed_at=clock()-age
                br.clear()
                app.toggle_arm()
                app.test_one('LF')
                self.assertFalse(app.armed or app.test_wheel or br.speed_frames())
            feed_healthy(ctrl)
            app.toggle_arm()
            self.assertTrue(app.armed)

    def test_breaks_require_new_explicit_action(self):
        clock=FakeClock()
        with gui_app(clock) as app:
            for mode in ('forward','ccw','mixed','single','rest'):
                for fault in ('timeout','crc','lost','epoch','disconnect','trip','bias'):
                    br,ctrl = prepare(app)
                    app.active = set()
                    if mode=='single':
                        app.test_one('RF')
                        self.assertIsNotNone(app.test_wheel)
                    else:
                        app.toggle_arm()
                        self.assertTrue(app.armed)
                    app.active = {'forward','cw'} if mode=='mixed' else (
                        set() if mode in ('single','rest') else {mode})
                    app._drive()
                    for i in (1,2):
                        clock.advance(.10)
                        feed_healthy(ctrl)
                        publish(br,i,-300*i)
                        app._drive()
                    if mode!='rest':
                        self.assertTrue(any(app.speeds.values()),(mode,fault))
                    br.clear()
                    clock.advance(.05)
                    if fault=='timeout':
                        clock.advance(.19)
                    elif fault=='crc':
                        query=br.ops_link.request()
                        br.ops_link.accept(packet(query,values(3,0))[:-1]+'?')
                        publish(br,4,0)  # good data returns before the next UI tick
                    elif fault=='lost':
                        br.ops_link.request()
                        publish(br,3,0)
                    elif fault=='disconnect':
                        br.alive=False
                    elif fault=='trip':
                        br.ops_trip=True
                    else:
                        publish(br,3,0,{'15':2} if fault=='epoch' else {'13':0})
                    feed_healthy(ctrl)
                    app._drive()
                    self.assertFalse(app.armed or app.test_wheel,(mode,fault))
                    self.assertEqual(stopped(br),{1,2,3,4})
                    self.assertFalse(br.speed_frames())
                    self.assertEqual(app.speeds,ZERO)
                    self.assertIsNone(app.heading.ref)
                    # No automatic restart when the sensor recovers.
                    br.alive=True
                    br.ops_trip=False
                    br.clear()
                    publish(br,4,0,{'14':2})
                    app._drive()
                    self.assertFalse(app.armed or app.test_wheel or br.speed_frames())

    def test_trip_messages_and_immediate_sender(self):
        b = x42s.SlcanBridge.__new__(x42s.SlcanBridge)
        for line in ('W,OPS','W,OPS_LOCK'):
            b.ops_trip=False
            b._handle_line(line)
            self.assertTrue(b.ops_trip)
        clock = FakeClock()
        with fake_monotonic(clock):
            br,ctrl = make_ctrl()
            br.ops_link = ops_display.OpsLink()
            ctrl.ops_guard = ops_guard.DriveBinding()
            publish(br,0)
            self.assertIsNone(ctrl.ops_guard.begin(br))
            real_send = br.send
            def send(addr,data):
                real_send(addr,data)
                if data[0]==0xf6:
                    br.ops_link.request()
                    br.ops_link.accept('OP2,!')
            br.send=send
            self.assertIs(ctrl.set_targets({1:20,2:20,3:20,4:20}),False)
            self.assertEqual(len(br.speed_frames()),1)
            self.assertEqual(stopped(br),{1,2,3,4})
            self.assertTrue(all(not m.target_rpm for m in ctrl.motors.values()))

    def test_periodic_sender_cannot_renew_after_loss(self):
        clock=FakeClock()
        with fake_monotonic(clock):
            br,ctrl=make_ctrl()
            br.ops_link=ops_display.OpsLink()
            ctrl.ops_guard=ops_guard.DriveBinding()
            publish(br,0)
            self.assertIsNone(ctrl.ops_guard.begin(br))
            ctrl.set_targets({1:13,2:13,3:-13,4:-13})
            br.clear()
            clock.advance(.231)
            with ctrl._lock:
                self.assertFalse(ctrl._refresh_locked(clock()))
            self.assertEqual(stopped(br),{1,2,3,4})
            self.assertFalse(br.speed_frames())
            publish(br,1,0,{'14':2})
            self.assertIs(ctrl.set_target(2,30),False)
            self.assertIs(ctrl.set_targets({2:30}),False)
            self.assertFalse(br.speed_frames())
            self.assertIsNone(ctrl.ops_guard.begin(br))
            ctrl.set_targets({1:8})
            self.assertEqual(br.speed_frames(),[(1,8)])

    def test_large_bias_requires_continuity_and_wheel_proof(self):
        with fake_monotonic(FakeClock()) as clock:
            for bias, learn, ok in [(62000,0,True), (63800,2,True), (63000,0,False),
                                    (-62000,2,False), (67000,2,False), (0,2,False)]:
                br=bridge()
                publish(br,0,0,{'7':62000})
                guard=ops_guard.DriveBinding()
                self.assertIsNone(guard.begin(br))
                clock.advance(.1)
                publish(br,1,0,{'7':bias,'14':learn})
                self.assertEqual(guard.check(br) is None,ok)
                if not ok:
                    clock.advance(.1)
                    publish(br,2,0,{'7':62000,'14':2})
                    self.assertIsNotNone(guard.check(br))

    def test_untrusted_stream_transitions(self):
        with fake_monotonic(FakeClock()) as clock:
            for override in ({'1':500},{'16':100},{'17':1},{'18':1},{'2':6},
                             {'15':3},{'19':1},{'20':1},{'21':1},{'7':11000}):
                br=bridge()
                publish(br,0)
                binding=ops_guard.DriveBinding()
                self.assertIsNone(binding.begin(br))
                clock.advance(.1)
                publish(br,1,0,override)
                self.assertIsNotNone(binding.check(br),override)
                clock.advance(.1)
                publish(br,2,0)
                self.assertIsNotNone(binding.check(br))


class TrackTests(unittest.TestCase):
    def test_position_scale_duplicate_wrap_and_loss(self):
        with fake_monotonic(FakeClock()) as clock:
            b,trace=bridge(),ops_track.Trace()
            for i in range(3):
                now=(0xffffffc0+100*i)&0xffffffff
                publish(b,i,12345,{'0':now,'1':now,'2':(65535+i)&65535,
                                   '3':802+i,'4':-904,'5':23456,'8':12000,'9':-5000})
                trace.sample(b)
                trace.sample(b)
                clock.advance(.1)
            self.assertEqual(len(trace.points),3)
            last=trace.points[-1]
            self.assertEqual(last.xy(False),(8.04,-9.04))
            self.assertEqual(last.xy(True),(-9.04,8.04))
            self.assertEqual(last.part,1)
            self.assertEqual((last.heading_deg,last.raw_deg),(12.345,23.456))
            self.assertEqual(math.hypot(last.vx_mm_s,last.vy_mm_s),13)
            clock.advance(.16)
            trace.sample(b)
            self.assertFalse(trace.live)
            self.assertEqual(len(trace.points),3)
            publish(b,9)
            trace.sample(b)
            self.assertEqual(trace.points[-1].part,2)
            publish(b,10,0,{'15':55})
            trace.sample(b)
            self.assertEqual(trace.points[-1].part,3)
            trace.sample(None)
            self.assertFalse(trace.live)
            self.assertEqual(len(trace.points),5)

    def test_csv_is_exact_and_never_swapped(self):
        with tempfile.TemporaryDirectory() as folder:
            path=ops_track.write_csv(ops_track.demo_path(),folder)
            self.assertEqual(ops_track.read_csv(path),ops_track.demo_path())
            for bad in ('=evil','nan','1e100','inf','1000000'):
                contents=','.join(ops_track.Point._fields)+'\n1,1,100,1,'+bad+',1,0,0,0,0\n'
                path.write_text(contents,encoding='utf-8')
                with self.assertRaises(ValueError):
                    ops_track.read_csv(path)
            path.write_text('not,an,ops,file\n',encoding='utf-8')
            with self.assertRaises(ValueError):
                ops_track.read_csv(path)

    def test_projection_never_distorts_and_all_points_fit(self):
        for points in (ops_track.demo_path(),ops_track.demo_path()[:1],[]):
            for swap in (True,False):
                x0,y0,s,grid=ops_track.projection(points,swap,448,268,1)
                self.assertTrue(s>0 and grid>0)
                for point in points:
                    x,y=point.xy(swap)
                    self.assertTrue(43 <= x0+x*s <= 405)
                    self.assertTrue(41 <= y0-y*s <= 227)
                if points:
                    x0,y0,s,grid=ops_track.projection(points,swap,448,268,4)
                    x,y=points[-1].xy(swap)
                    self.assertAlmostEqual(x0+x*s,224)
                    self.assertAlmostEqual(y0-y*s,134)

    def test_live_and_demo_never_mix(self):
        clock=FakeClock()
        with gui_app(clock) as app, tempfile.TemporaryDirectory() as folder:
            p=app.track
            p.folder=Path(folder)
            p.buttons['演示'].invoke()
            clock.advance(2)
            p.update(None,False)
            self.assertTrue(p.playback)
            self.assertFalse(p.trace.points)
            self.assertIsNone(app.ctrl)
            self.assertTrue(any('模拟' in p.header.itemcget(i,'text') for i in p.header.find_all()))
            b=bridge()
            publish(b,0,1000,{'3':500,'4':1200})
            p.update(b,True)
            self.assertIsNone(p.playback)
            self.assertEqual(len(p.trace.points),1)
            p.demo()
            p.clear()
            p.save()
            self.assertIsNone(p.playback)
            self.assertEqual(len(p.trace.points),1)
            self.assertFalse(list(p.folder.iterdir()))
            p.exchange()
            p.magnify()
            p.update(b,False)
            self.assertEqual(p.zoom,2)
            self.assertTrue(p.swap)
            p.save()
            self.assertEqual(ops_track.read_csv(next(p.folder.iterdir()))[0].xy(False),(5,12))
            p.update(None,False)
            p.demo()
            clock.advance(8)
            p.update(None,False)
            self.assertEqual(len(p.trace.points),1)
            p.demo()
            p.update(None,False)
            self.assertIsNone(p.playback)
            self.assertFalse(p.trace.live)
            p.clear()
            self.assertFalse(p.trace.points)

    def test_history_play_pause_seek(self):
        clock=FakeClock()
        with gui_app(clock) as app:
            p=app.track
            p.history()
            p.update(None,False)
            points, name, _ = p.playback
            self.assertEqual(len(points),151)
            self.assertEqual({pt.part for pt in points},set(range(1,9)))
            self.assertTrue(all(t1<t2 for t1,t2 in zip(p._times,p._times[1:])))
            self.assertGreater(p._times[-1],14.)
            self.assertLess(p._times[-1],18.)
            clock.advance(1.)
            p._pause(None)
            p.update(None,False)
            key=p._key
            clock.advance(3.)
            p.update(None,False)
            self.assertEqual(key,p._key)
            p._seek(SimpleNamespace(x=p.WIDTH))
            p.update(None,False)
            self.assertEqual(p._key[-2],points[-1])
            p._seek(SimpleNamespace(x=0))
            p.update(None,False)
            self.assertEqual(p._key[-2],points[0])
            p._pause(None)
            clock.advance(.4)
            p.update(None,False)
            self.assertGreater(p._key[-2].tick_ms,points[0].tick_ms)
            self.assertFalse(p.trace.points or app.armed or app.bridge or app.ctrl)

    def test_max_points_and_long_drawing(self):
        clock=FakeClock()
        with gui_app(clock) as app:
            p=app.track
            b=bridge()
            for i in range(4210):
                clock.advance(.1)
                publish(b,i,0,{'3':i*10,'4':round(math.sin(i*.01)*4000)})
                p.trace.sample(b)
            self.assertEqual(len(p.trace.points),4000)
            self.assertEqual(p.trace.points[0].seq,210)
            p.update(b,False)
            begin=time.perf_counter()
            for i in range(10):
                p.draw(list(p.trace.points),'实时',True)
            avg_ms=(time.perf_counter()-begin)*100
            print(f'Track UI 4000 stored points: {avg_ms:.2f} ms mean redraw (10 draws)')
            self.assertLess(avg_ms,40)
            self.assertLess(len(p.plot.find_all()),100)


if __name__=='__main__':
    unittest.main()
