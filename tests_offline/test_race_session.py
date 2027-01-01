"""Hidden Tk, simulated wheel and CAN2 telemetry only. Never open hardware."""
import binascii
import unittest

import ops_display
import race_observation as ob
from test_keyboard_drive import FakeClock, fake_monotonic, feed_speed
from test_linked_main import linked
from test_ops_heading import packet,values


def publish(b,i,quiet=True,x=0,y=0):
    row = values(i,0)
    row[0]=row[1]=(20*i)&0xffffffff
    row[3],row[4],row[14]=x,y,2 if quiet else 0
    assert b.ops_link.accept(packet(b.ops_link.request(),row))


def response(token,t,**change):
    stamp = t & 0xffffffff
    fields = dict(tick=stamp, unsafe=0, sv=3, pv=3, moving=7,
                  s0=0, st0=stamp, pn0=1, pm0=0, pt0=stamp,
                  s1=0, st1=stamp, pn1=0, pm1=0, pt1=stamp,
                  ys=0, yv=0, yp=0, yvel=0, yrx=0)
    fields.update(change)
    body = f'UO,{token:04X},'+','.join(map(str,fields.values()))
    return f'{body},{binascii.crc_hqx(body.encode(),65535):04X}'


def observe(w,t,**change):
    assert w.request() is not None
    w.accept(response(w.token,t,**change))


class Watch(unittest.TestCase):
    def test_crc_token_field_types_and_exact_timing(self):
        p = response(7,100)
        self.assertIsNotNone(ob.decode(p,7))
        for line in (p[:-1], p+'0', p.replace('100','101',1),response(7,0,pn0=2),
                     response(7,0,s1=32768),response(7,0,s0='5.0'),response(7,0,pm1=-1)):
            self.assertIsNone(ob.decode(line,7))
        self.assertIsNone(ob.decode(p,9))
        self.assertIsNone(ob.issue(ob.decode(response(7,3,st0=0xfffffff0),7)))
        self.assertTrue(ob.issue(ob.decode(response(7,405,st0=25),7)))

    def test_zs02_id6_speed_age_includes_request_time(self):
        # ZS02 completed under the old MCU-only check. The current upper
        # bound includes the entire request interval, even before the next poll.
        sample = dict(st1=544880)
        d = ob.decode(response(7,545239,**sample),7)
        reason = '升降或伸缩反馈延迟'
        self.assertIsNone(ob.issue(d))
        self.assertIsNone(ob.sample_age_issue(d,.020999))
        self.assertEqual(ob.sample_age_issue(d,.021),reason)
        with fake_monotonic(FakeClock()) as t:
            w=ob.AxisWatch()
            observe(w,545189)
            self.assertIsNone(w.bind())
            t.advance(.05)
            self.assertTrue(w.request())
            t.advance(.0316218)
            w.accept(response(w.token,545239,**sample))
            self.assertEqual(w.fault,reason)
            t.advance(.02)
            observe(w,545289)
            self.assertEqual(w.check(),reason)
            self.assertEqual(w.first_event()['axes'],d)

    def test_initial_probe_cannot_hide_a_brief_motion_or_cached_counter_change(self):
        for change in (dict(s0=1),dict(s1=-1),dict(moving=8),dict(yp=1),
                       dict(unsafe=1),dict(yvel=2),dict(ys=9),dict(yv=1)):
            with self.subTest(change=change),fake_monotonic(FakeClock()) as t:
                w=ob.AxisWatch()
                observe(w,120,sv=0,pv=0)
                t.advance(.05)
                observe(w,170,**change)
                t.advance(.05)
                observe(w,220)
                self.assertTrue(w.bind())
                self.assertIsNotNone(w.fault)

    def test_first_fault_is_retained_after_newer_zero_replies(self):
        with fake_monotonic(FakeClock()) as t:
            w=ob.AxisWatch()
            observe(w,280)
            self.assertIsNone(w.bind())
            t.advance(.05)
            observe(w,330,s0=-1,st0=316,moving=8)
            t.advance(.05)
            observe(w,380,moving=8)
            self.assertEqual(w.read()[1]['s0'],0)
            self.assertIn('ID5',w.check())
            snap=w.first_event()
            self.assertEqual(snap['axes']['s0'],-1)
            self.assertEqual(snap['axes']['st0'],316)
            self.assertEqual(snap['counter_delta'],1)
            snap['axes']['s0']=0
            self.assertEqual(w.first_event()['axes']['s0'],-1)
            w.wheel_speed(2,88)
            self.assertEqual(w.first_event()['axes']['s0'],-1)

    def test_preflight_speed_and_invalid_frames_inhibit_binding(self):
        for event in ('speed','invalid'):
            with self.subTest(event=event),fake_monotonic(FakeClock()) as t:
                w=ob.AxisWatch()
                if event=='speed':
                    w.wheel_speed(3,86)
                    w.wheel_speed(3,0)
                else:
                    w.request()
                    w.accept('UO,ERR')
                t.advance(.05)
                observe(w,300)
                self.assertTrue(w.bind())
                self.assertIsNone(w.reference)
                if event=='speed':self.assertEqual(w.first_event()['wheel'],(3,86))

    def test_fault_between_scans_is_latched(self):
        for problem in (dict(s0=-1),dict(s1=1),dict(pm0=3),dict(pm1=3),
                        dict(moving=8),dict(sv=1),dict(unsafe=1),dict(yv=1),
                        dict(ys=2),dict(yvel=1),dict(yrx=1),dict(pt1=101)):
            with self.subTest(case=problem),fake_monotonic(FakeClock()) as clock:
                w=ob.AxisWatch()
                observe(w,450)
                self.assertIsNone(w.bind())
                clock.advance(.05)
                observe(w,500,**problem)
                clock.advance(.05)
                observe(w,550)
                self.assertTrue(w.check())
                self.assertTrue(w.bind())

    def test_done_requires_explicit_observation_and_fixed_position(self):
        import ops_guard
        from mechanism_client import parse_status
        from test_parallel_client import status
        done=parse_status(status(ready='07',mix=1,uack=1,jh=1,xhost=1,vp=1,sr=1,js=9,zw=0))
        self.assertFalse(ops_guard.chassis_only_status_ok(done))
        self.assertTrue(ops_guard.chassis_only_status_ok(done,observed_done=True))
        for field,v in (('busy',1),('jh',2),('js',10),('va',1),('zw',1),('armed',1),('ready',1),('fault',1)):
            self.assertFalse(ops_guard.chassis_only_status_ok(dict(done,**{field:v}),observed_done=True))
        for field,v in (('yp',3193),('ys',0),('yvel',2),('yvel',-2),('s0',-1),('s1',1),('moving',223),('pm0',1),('yv',0)):
            with self.subTest(field=field,v=v),fake_monotonic(FakeClock()) as clock:
                w=ob.AxisWatch(done_at=(3192,222))
                state=dict(ys=9,yv=1,yp=3192,yvel=-1,yrx=470,moving=222)
                observe(w,490,**state)
                self.assertIsNone(w.bind())
                clock.advance(.05)
                observe(w,540,**dict(state,yvel=1))
                self.assertIsNone(w.check())
                clock.advance(.05)
                observe(w,590,**dict(state,**{field:v}))
                clock.advance(.05)
                observe(w,640,**state)
                self.assertTrue(w.check())

    def test_timeout_sequence_and_wrap(self):
        for event in ('invalid','old','stale','delay','backwards','wheel'):
            with self.subTest(case=event),fake_monotonic(FakeClock()) as clock:
                w=ob.AxisWatch()
                observe(w,0xfffffff0)
                self.assertIsNone(w.bind())
                clock.advance(.05)
                observe(w,34)
                self.assertIsNone(w.check())
                if event=='stale':
                    clock.advance(.161)
                elif event=='wheel':
                    w.wheel_speed(2,85)
                    self.assertIsNone(w.check())
                    w.wheel_speed(2,86)
                    w.wheel_speed(2,0)
                else:
                    w.request()
                    if event=='delay':clock.advance(.086)
                    w.accept('bad' if event=='invalid' else
                             response((w.token-int(event=='old'))&65535,33 if event=='backwards' else 84))
                self.assertTrue(w.check())


class Keyboard(unittest.TestCase):
    def start(self,ctx,warm=False):
        a,p,b,c,t,held,writes,update = ctx
        b.ops50=True
        b.ops_link=ops_display.OpsLink(True)
        b.axis_watch=None
        a.cfg.max_rpm=120
        a.var_strafe.set(80)
        a._reset_speed_profile()
        def tick(dt=.04,**extra):
            i=round(50*(t()-1000)+dt*50)
            publish(b,i)
            if b.axis_watch:
                stamp=round((t()+dt)*1000)
                if warm:
                    observe(b.axis_watch,stamp,ys=9,yv=1,yp=3192,yvel=-1,yrx=stamp-30)
                else:
                    observe(b.axis_watch,stamp)
            update(dt,vp=1,sr=1,js=9 if warm else 0,zw=0,**extra)
        for _ in range(8):
            tick(.08)
            a.unlock.track_rest(t())
        self.assertEqual(a.speed_profile,'fine')
        a.profile_buttons['race'].invoke()
        self.assertEqual(a.speed_profile,'race')
        a.toggle_arm()
        self.assertIn('UNR3C\r',writes)
        b.mechanism_readback=(t()+.008,'UNR,ok=1,valid=0,reg=60,raw=00000000,at=500')
        tick(.06,busy=1)
        tick(.06,busy=1)
        self.assertIn('UNR?\r',writes)
        b.mechanism_readback=(t()+.008,'UNR,ok=1,valid=1,reg=60,raw=41C00000,at=514')
        tick()
        tick()
        self.assertEqual(a.unlock.phase,'observe')
        return tick

    def arm(self,ctx):
        a,p,b,c,t,held,writes,update = ctx
        tick=self.start(ctx)
        for _ in range(17):tick(.08)
        self.assertTrue(a.armed,list(a._log_queue)[-5:])
        self.assertFalse(any(w.startswith(('UE','UB','UV','UR')) for w in writes))
        self.assertFalse(any(b.speed_frames()))
        self.assertIs(b.axis_watch,a.binding._axis_watch)
        return tick

    def drive(self,ctx,keys=('forward',)):
        a,p,b,c,t,held,writes,update = ctx
        tick=self.arm(ctx)
        a.active=set(keys)
        for j in range(3):
            tick(.08 if j<2 else .06)
            a._drive(t())
            self.assertTrue(a.armed,list(a._log_queue)[-5:])
        for _ in range(4):
            t.advance(.02)
            publish(b,round((t()-1000)*50))
            observe(b.axis_watch,round(t()*1000))
            a._drive(t())
            self.assertTrue(a.armed,list(a._log_queue)[-5:])
        self.assertTrue(any(a.sent.values()),a.race.note)
        return tick

    def test_completed_yaw_quiet_observation_without_reset_or_axis_writes(self):
        for event in ('position','velocity','underlying','enable','release'):
            with self.subTest(case=event),linked() as ctx:
                a,p,b,c,t,held,writes,update=ctx
                tick=self.start(ctx,True)
                for _ in range(17):tick(.08)
                self.assertTrue(a.armed,list(a._log_queue)[-4:])
                self.assertEqual(b.axis_watch.done_at,(3192,7))
                a._drive(t())
                self.assertTrue(a.armed)
                if event=='release':
                    a.toggle_arm()
                else:
                    t.advance(.04)
                    d=dict(ys=9,yv=1,yp=3192,yvel=0,yrx=round(t()*1000),moving=7)
                    if event=='position':d['yp']+=1
                    if event=='velocity':d['yvel']=2
                    if event=='underlying':d['moving']+=1
                    if event=='enable':d['ys']=4
                    observe(b.axis_watch,round(t()*1000),**d)
                    tick(.06)
                    a._drive(t())
                self.assertFalse(a.armed or any(a.sent.values()))
                self.assertIsNone(b.axis_watch)
                self.assertFalse(any(w.startswith(('UE','UB','UV','UR','UQ')) for w in writes))

    def test_cold_arm_release_and_no_restart(self):
        with linked('01') as ctx:
            a,p,b,c,t,held,writes,update = ctx
            tick=self.drive(ctx,('forward','right'))
            self.assertEqual(a._gear_rpm(2),72)
            self.assertEqual(sum(bool(v) for v in a.sent.values()),2)
            a._redraw()
            a.active={'forward'}
            a._drive(t())
            self.assertFalse(any(a.sent.values()))
            self.assertTrue(a.race.blocked)
            n=len(b.speed_frames())
            for _ in range(9):
                tick(.08)
                c._speed_plan(t())
                a._drive(t())
            self.assertFalse(any(v for _,v in b.speed_frames()[n:]))
            self.assertFalse(any(w.startswith(('UE','UB','UV','UR')) for w in writes))
            a.active=set()
            a._drive(t())
            self.assertFalse(a.race.blocked)
            a.toggle_arm()
            self.assertFalse(a.armed)
            self.assertIsNone(b.axis_watch)
            a.profile_buttons['fine'].invoke()
            self.assertEqual(a.speed_profile,'fine')

    def test_disallow_hot_axis_or_unobserved_session(self):
        for cause in ('jl','focus','change','lost','status','cancel','speed','lift','timeout','controller'):
            with self.subTest(cause=cause), linked('01') as ctx:
                a,p,b,c,t,held,writes,update = ctx
                if cause=='cancel':
                    self.start(ctx)
                    a.toggle_arm()
                    self.assertFalse(a.armed or a.unlock.pending or b.axis_watch)
                    continue
                self.drive(ctx)
                if cause=='jl':held.add(74)
                if cause=='focus':a.keys.focused=lambda:False
                if cause=='change':b.axis_watch=ob.AxisWatch()
                if cause=='lost':b.axis_watch=None
                if cause=='status':b.mechanism_status=(t()-.501,b.mechanism_status[1])
                if cause=='timeout':t.advance(.125)
                if cause=='speed':
                    feed_speed(c,2,88)
                    feed_speed(c,2,77)
                if cause=='lift':
                    t.advance(.02)
                    observe(b.axis_watch,round(t()*1000),s0=1)
                if cause=='controller':b.mechanism_rejection=(t(),'rejected')
                a._drive(t())
                self.assertFalse(a.armed)
                self.assertIsNone(b.axis_watch)
                self.assertFalse(any(a.sent.values()))
                self.assertTrue(any(f[0]==0xfe for _,f in b.frames))
                self.assertFalse(any(w.startswith(('UE','UB','UV','UR')) for w in writes))

    def test_event_log_keeps_trigger_and_latest_separate(self):
        with linked('01') as ctx:
            a,p,b,c,t,held,writes,update=ctx
            self.drive(ctx)
            saved=[]
            a._record_event=lambda k,data:saved.append((k,data))
            t.advance(.02)
            observe(b.axis_watch,round(t()*1000),s0=1,moving=8)
            t.advance(.02)
            observe(b.axis_watch,round(t()*1000),moving=8)
            a._drive(t())
            self.assertFalse(a.armed)
            event,=[q for k,q in saved if k=='race_stop']
            self.assertEqual(event['axes']['s0'],0)
            self.assertEqual(event['first_event']['axes']['s0'],1)
            self.assertEqual(event['first_event']['counter_delta'],1)
            self.assertFalse(any(a.sent.values()))

    def test_race_stops_before_diagnostics(self):
        with linked('01') as ctx:
            a,p,b,c,t,held,writes,update=ctx
            self.drive(ctx)
            b.frames.clear()
            observed=[]
            def broken():
                observed.append({mid for mid,f in b.frames if f[0]==0xfe})
                raise RuntimeError('damaged diagnostic')
            b.axis_watch.read=broken
            a.emergency_stop('stop')
            self.assertEqual(observed,[{1,2,3,4}])
            self.assertFalse(a.armed or any(a.sent.values()) or b.axis_watch)

    def test_crossing_limit_during_coast_locks_all_wheels(self):
        with linked('01') as ctx:
            a,p,b,c,t,held,writes,update=ctx
            self.drive(ctx)
            a.active.clear()
            a._drive(t())
            self.assertIsNotNone(a.race.release)
            t.advance(.04)
            publish(b,round((t()-1000)*50),False,0,-3300)
            observe(b.axis_watch,round(t()*1000))
            b.frames.clear()
            a._drive(t())
            self.assertFalse(a.armed or any(a.sent.values()))
            self.assertIn('制动超出',a.race_notice)
            self.assertEqual({mid for mid,f in b.frames if f[0]==0xfe},{1,2,3,4})

    def test_held_key_through_full_segments(self):
        from test_encoder_manual import en
        from test_keyboard_drive import feed_wheel
        from test_line_assist import actions,components
        from race_line import MM_PER_RPM_S
        from wheel_sync import COUNTS_PER_RPM_S
        import drive

        for command in ('W','S','A','D','WA','WD','SA','SD'):
            with self.subTest(key=command), linked('01') as ctx:
                a,p,b,c,t,held,writes,update=ctx
                self.arm(ctx)
                a.active=actions(command)
                s0 = round((t()-1000)*50)
                pos = dict.fromkeys(c.motors,0.)
                x=y=0.
                stop=None
                peak=0
                for i in range(1,410):
                    t.advance(.02)
                    if i%5 in (2,0):
                        publish(b,s0+i,not any(a.sent.values()),round(x*100),round(y*100))
                        observe(b.axis_watch,round(t()*1e3))
                        b.encoder_link.accept(en(b.encoder_link,round(t()*1000)))
                    for mid,rpm in a.sent.items():
                        pos[mid]+=rpm*COUNTS_PER_RPM_S*.02
                    if i%5==0:
                        b.mechanism_status=(t(),b.mechanism_status[1])
                        p.tick()
                        for mid,rpm in a.sent.items():
                            feed_wheel(c,mid,rpm=rpm,position=round(pos[mid]))
                        c._speed_plan(t())
                    a._drive(t())
                    self.assertTrue(a.armed, (i,a.race_notice,list(a._log_queue)[-3:]))
                    peak=max(peak,max(map(abs,a.sent.values())))
                    if stop is None and a.race.release is not None:
                        stop=i
                    if stop is not None:
                        self.assertFalse(any(a.sent.values()))
                        if i-stop>=75:break
                    f,l,_=components(a.speeds)
                    x+=f*MM_PER_RPM_S*.02
                    y-=l*MM_PER_RPM_S*.02
                self.assertIsNotNone(stop,a.race.note)
                self.assertAlmostEqual((x*x+y*y)**.5,800,delta=15)
                self.assertIsNotNone(a.race.settled)
                self.assertEqual(a.race.settled['keys'],command)
                self.assertTrue(a.race.settled['distance_stop'])
                self.assertAlmostEqual(a.race.settled['along_error'],(x*x+y*y)**.5-800,delta=.02)
                self.assertEqual(peak,80 if command in ('W','S') else 72)
                self.assertFalse(any(w.startswith(('UE','UB','UV','UR')) for w in writes))
                self.assertTrue(a.race.blocked)
                a.active.clear()
                a._drive(t())
                self.assertFalse(a.race.blocked)

    def test_cancel_braking_input_and_key_release(self):
        with linked('01') as ctx:
            a,p,b,c,t,held,writes,update = ctx
            tick=self.drive(ctx)
            a.active.clear()
            a._drive(t())
            self.assertFalse(any(a.sent.values()))
            self.assertEqual(a.race.release, t())
            a.active={'back'}
            for _ in range(12):
                tick(.08)
                c._speed_plan(t())
                a._drive(t())
                self.assertFalse(any(a.sent.values()))
            self.assertTrue(a.armed)
            self.assertTrue(a.race.blocked)
            self.assertEqual(a.race.keys,frozenset())
            self.assertIsNotNone(a.race.settled)
            self.assertFalse(a.race.settled['distance_stop'])
            self.assertIsNone(a.race.settled['along_error'])

    def test_plausible_endpoint_after_pose_jump_is_not_logged_as_settled(self):
        with linked('01') as ctx:
            a,p,b,c,t,held,writes,update=ctx
            self.drive(ctx)
            a.active.clear()
            a._drive(t())
            t.advance(.04)
            publish(b,round((t()-1000)*50),False,20000,0)
            observe(b.axis_watch,round(t()*1000))
            a._drive(t())
            self.assertIn('定位跳变',a.race_notice)
            self.assertFalse(a.armed or any(a.sent.values()) or a.race.settled)

    def test_wheel_zero_is_not_a_ground_stop(self):
        from test_keyboard_drive import feed_position
        for fault in ('ground','encoder'):
            with self.subTest(problem=fault),linked('01') as ctx:
                a,p,b,c,t,held,writes,update=ctx
                self.drive(ctx)
                a.active.clear()
                a._drive(t())
                for i in range(1,31):
                    update(.08,vp=1,sr=1,js=0,zw=0)
                    publish(b,round((t()-1000)*50),False,i*70 if fault=='ground' else 0,0)
                    observe(b.axis_watch,round(t()*1000))
                    if fault=='encoder':
                        feed_position(c,1,i*90)
                    c._speed_plan(t())
                    a._drive(t())
                    self.assertIsNone(a.race.settled)
                    self.assertFalse(any(a.sent.values()))
                    if not a.armed:break
                self.assertFalse(a.armed)
                self.assertIn('未确认停稳',a.race_notice)

    def test_review_only_while_disconnected(self):
        import keyboard_drive as kd
        from test_keyboard_drive import gui_app
        from unittest.mock import patch
        with patch.object(kd.os,'startfile',create=True) as launch, patch.object(kd.x42s,'list_ports',return_value=[]):
            with gui_app(FakeClock()) as a:
                a.btn_review.invoke()
                launch.assert_called_once_with(str(kd.RACE_REVIEW))
            launch.reset_mock()
            with linked('01') as ctx:
                ctx[0].btn_review.invoke()
                self.drive(ctx)
                ctx[0]._open_race_review()
            launch.assert_not_called()

    def test_forbid_spin_or_single_wheel(self):
        with linked('01') as ctx:
            a,p,b,c,t,held,writes,update = ctx
            tick=self.arm(ctx)
            for _ in range(3):
                tick(.08)
                a.active={'ccw'}
                a._drive(t())
            self.assertFalse(any(a.sent.values()))
            a.test_one('LR')
            self.assertFalse(a.armed or a.test_wheel)
            self.assertFalse(any(v for _,v in b.speed_frames()))
            self.assertIsNone(b.axis_watch)

if __name__=='__main__':
    unittest.main()
