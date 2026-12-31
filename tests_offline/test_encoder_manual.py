"""Manual profile and writer tests. No serial, GPIO or hardware access."""
import binascii
import unittest
from unittest.mock import patch
from types import SimpleNamespace
import x42s
import ops_guard
from encoder_link import EncoderLink


def en(link, ms, masks='F,F,F,F,F,1', epoch=7, token=None):
    query=link.request()
    key=query[2:6] if token is None else token
    s=f'EN1,{key},{ms&0xffffffff:08X},{epoch:04X},{masks}'
    return s+f',{binascii.crc_hqx(s.encode("ascii"),65535):04X}'


class ManualHandshake(unittest.TestCase):
    @patch('time.sleep',return_value=None)
    def test_dual_handshake_and_strict_no_fallback(self,_):
        for first,last,strict,success in (
                ('LENC1G','LENC1G',False,True),('LOPS2G','LOPS2G',False,True),
                ('LENC1G','LOPS2G',False,False),('LOPS2G','LENC1G',False,False),
                ('LENC1G','LENC1G',True,False),('LOPS2','LOPS2',False,False),
                ('LENC1','LENC1',False,False),('LNAV1','LNAV1',False,False)):
            calls=[]; replies=iter((first,last))
            b=x42s.SlcanBridge.__new__(x42s.SlcanBridge)
            b.errors=0;b._write=calls.append
            def answer(cmd,*a,**kw):
                calls.append(cmd)
                return next(replies) if cmd=='L?' else 'LENC1G' if cmd=='L3' else 'V1013' if cmd=='V' else ''
            b._command=answer
            if success:
                b.open_channel(require_drive=True)
                self.assertEqual(b.encoder_v1,first=='LENC1G')
                if b.encoder_v1:
                    self.assertLess(calls.index('L3'),calls.index('O'))
                    self.assertNotIn('UL?',calls)
                self.assertNotEqual(b.encoder_v1,b.ops_v2)
                b.poll_ops();self.assertTrue(calls[-1].startswith('PE' if b.encoder_v1 else 'P2'))
            else:
                with self.assertRaises(x42s.BridgeError):
                    b.open_channel(require_ops=strict,require_drive=not strict)
                if first==last:self.assertNotIn('O',calls)

    def setUp(self):
        self.clock=patch('time.monotonic',return_value=10.)
        self.tm=self.clock.start()
        self.addCleanup(self.clock.stop)
        self.link=EncoderLink()
        self.b=SimpleNamespace(encoder_v1=True,ops_v2=False,alive=True,ops_trip=False,
                               wheel_timeout=False,encoder_link=self.link)
        self.g=ops_guard.DriveBinding()

    def test_masks_independent_and_disabled_enable_only(self):
        for i in range(5):
            masks=['F']*5+['1'];masks[i]='D'
            if i!=4:masks[5]='0'
            self.link.accept(en(self.link,int(self.tm.return_value*1000),','.join(masks)))
            self.assertTrue(self.g.begin(self.b))
            self.assertEqual(ops_guard.startup(self.b,allow_disabled=True)[0] is None,i==3)
            self.tm.return_value+=.05

    def test_token_crc_expiry_wrap_and_latched_rearm(self):
        for case in ('crc','wrong_token','aged','stale','gap','epoch','release','invalid','timeout','op2'):
            self.set_link()
            self.tm.return_value+=.05
            self.link.accept(en(self.link,19,'F,F,F,F,0,1'))
            self.assertIsNone(self.g.check(self.b))
            self.tm.return_value+=.05
            if case=='crc':self.link.accept(en(self.link,69)+'0')
            elif case=='wrong_token':self.link.accept(en(self.link,69,token='XXXXX'))
            elif case=='aged':
                line=en(self.link,69);self.tm.return_value+=.081;self.link.accept(line)
            elif case=='stale':self.tm.return_value+=.25
            elif case=='gap':self.link.accept(en(self.link,19))
            elif case=='epoch':self.link.accept(en(self.link,69,epoch=8))
            elif case=='release':self.link.accept(en(self.link,69,'F,F,F,F,0,0'))
            elif case=='invalid':self.link.accept(en(self.link,69,'F,F,0,F,F,1'))
            elif case=='timeout':self.b.wheel_timeout=True
            elif case=='op2':self.b.ops_v2=True
            self.assertTrue(self.g.check(self.b),case)
            self.b.wheel_timeout=False;self.b.ops_v2=False
            self.tm.return_value+=.05;self.link.accept(en(self.link,119))
            self.assertTrue(self.g.check(self.b),case)

    def set_link(self):
        self.link=self.b.encoder_link=EncoderLink()
        self.link.accept(en(self.link,-31))
        self.assertIsNone(self.g.begin(self.b))

    def test_serial_rejection_invalidates_only_current_binding(self):
        self.b.errors=2;self.set_link()
        self.assertIsNone(self.g.check(self.b))
        self.b.errors+=1
        self.assertTrue(self.g.check(self.b))
        self.tm.return_value+=.05;self.link.accept(en(self.link,19))
        self.assertTrue(self.g.check(self.b))
        self.assertIsNone(self.g.begin(self.b))
        self.assertIsNone(self.g.check(self.b))

    def test_failed_sample_cannot_be_hidden_between_checks(self):
        self.set_link()
        self.tm.return_value+=.05;self.link.accept(en(self.link,19,'F,F,F,F,0,0'))
        self.tm.return_value+=.05;self.link.accept(en(self.link,69))
        self.assertTrue(self.g.check(self.b))
        self.assertIsNone(self.g.begin(self.b))
        self.assertIsNone(self.g.check(self.b))
        self.g.end();self.assertTrue(self.g.check(self.b))


def ready_for_joint_drive(app,br,clock):
    from test_parallel_client import status
    br.mechanism_status=(clock(),status(ready="07",mix=1,uack=1,ymax=5000,jh=1,xhost=1))
    br._write=lambda msg:None
    app.mechanisms.key_down=lambda _:False
    app.mechanisms.tick()


class ManualUI(unittest.TestCase):
    def test_fine_mode_follows_en1_gear_and_only_changes_at_rest(self):
        from test_keyboard_drive import FakeClock, feed_healthy, gui_app, make_ctrl
        clock=FakeClock()
        with gui_app(clock) as app:
            br,ctrl=make_ctrl()
            br.encoder_v1=True;br.ops_v2=False;br.encoder_link=EncoderLink()
            app.bridge=br;app.ctrl=ctrl
            br.encoder_link.accept(en(br.encoder_link,10))
            feed_healthy(ctrl)
            app.cfg.rot_ratio=1.0  # the vehicle profile; lower operator values still scale below the cap
            old=list(app.cfg.gears)
            ready_for_joint_drive(app,br,clock)
            app._reset_speed_profile()
            self.assertEqual(app._gear_rpm(1),min(old[1],30))
            app.profile_buttons["fine"].invoke()
            self.assertEqual(app._gear_rpm(1),12)
            self.assertEqual(app._gear_rpm(1,turn=True),8)
            app.toggle_arm()
            self.assertTrue(app.armed)
            app.var_profile.set("linked");app._change_speed_profile()
            self.assertTrue(app.var_profile.get()=="fine")
            with patch.object(ctrl,'enable_all',side_effect=AssertionError('enable while armed')):
                app.enable_all()
            for ms,actions,cap in ((50,{'forward'},12),(90,{'right'},12),
                                   (130,{'cw'},8),(170,{'ccw','forward'},8)):
                clock.advance(.04)
                br.encoder_link.accept(en(br.encoder_link,ms))
                feed_healthy(ctrl)
                app.active=actions
                app._drive()
                self.assertEqual(max(map(abs,app.requested_speeds.values())),cap)
            app.active=set();app._drive()
            app._set_armed(False)
            clock.advance(.04)
            feed_healthy(ctrl)
            br.encoder_link.accept(en(br.encoder_link,210,'F,F,F,F,0,1'))
            app.var_profile.set("linked");app._change_speed_profile()
            self.assertTrue(app.var_profile.get()=="fine")
            clock.advance(.04)
            br.encoder_link.accept(en(br.encoder_link,250))
            app.var_profile.set("linked");app._change_speed_profile()
            self.assertFalse(app.var_profile.get()=="fine")
            self.assertEqual(app._gear_rpm(1),min(old[1],30))
            self.assertEqual(old,app.cfg.gears)
            app._reset_speed_profile()
            self.assertFalse(app.var_profile.get()=="fine")
            br.encoder_v1=False;br.ops_v2=True
            self.assertEqual(app._gear_rpm(1,turn=True),old[1])

    def test_manual_no_heading_drive_stop_and_release(self):
        from test_keyboard_drive import FakeClock, feed_healthy, gui_app, make_ctrl
        clock=FakeClock()
        with gui_app(clock) as app:
            br,ctrl=make_ctrl()
            br.encoder_v1=True;br.ops_v2=False;br.encoder_link=EncoderLink()
            app.bridge=br;app.ctrl=ctrl
            br.encoder_link.accept(en(br.encoder_link,10))
            feed_healthy(ctrl)
            ready_for_joint_drive(app,br,clock)
            app.toggle_arm()
            self.assertTrue(app.armed)
            app.active={'forward'}
            with patch.object(app.heading,'apply',side_effect=AssertionError('unexpected OPS input')):
                for ms in range(50,351,50):
                    clock.advance(.05)
                    br.encoder_link.accept(en(br.encoder_link,ms,'F,F,F,F,0,1'))
                    feed_healthy(ctrl)
                    app._drive()
            self.assertTrue(app.armed and any(app.speeds.values()))
            app.active=set()
            app._drive()
            self.assertFalse(any(app.sent.values()))
            app.active={'cw'}
            app._drive()
            clock.advance(.24);feed_healthy(ctrl);app._drive()
            self.assertFalse(app.armed)
            self.assertEqual({i for i,f in br.frames if f==x42s.FRAME_STOP},{1,2,3,4})

    def test_already_prepared_or_stale_cannot_restart_the_axis(self):
        from test_keyboard_drive import FakeClock, gui_app, make_ctrl
        from test_parallel_client import status
        clock=FakeClock()
        with gui_app(clock) as app:
            br,ctrl=make_ctrl()
            writes=[];br._write=writes.append
            app.bridge=br;app.ctrl=ctrl
            p=app.mechanisms;p.bridge=br
            p.client.receive(status(ready="07"),clock())
            p.enable_axis(1);p.enable_axis(2)
            self.assertEqual(writes,[])
            self.assertFalse(p.preparation.active or p.busy())
            p.client.receive(status(ready="01"),clock())
            app.test_wheel=("LF",clock()+1)
            p.enable_axis(1);p.enable_axis(2)
            self.assertEqual(writes,[])
            app.test_wheel=None
            clock.advance(.51)
            p.enable_axis(1);p.enable_axis(2)
            self.assertEqual(writes,[])
            p.client.receive(status(ready="01",busy=1),clock())
            p.enable_axis(1)
            self.assertEqual(writes,[])
            p.client.receive(status(ready="05"),clock())
            p.enable_axis(1)
            self.assertEqual(writes,["UE1\rU?\r"])

    def test_no_driver_emergency_on_preparation_or_quick_double_click(self):
        from test_keyboard_drive import FakeClock, gui_app, make_ctrl
        from test_parallel_client import status
        clock=FakeClock()
        with gui_app(clock) as app:
            br,ctrl=make_ctrl()
            writes=[];br._write=writes.append
            app.bridge=br;app.ctrl=ctrl
            p=app.mechanisms;p.bridge=br
            p.client.receive(status(ready='01'),clock())
            p.enable_axis(1)
            self.assertTrue(p.busy())
            before=list(writes)
            p.enable_axis(2)
            self.assertEqual(before,writes)
            clock.advance(.2)
            p.client.receive(status(ready='01',busy=1),clock())
            p.enable_axis(2)
            self.assertEqual(before,writes)
            clock.advance(.3)
            p.client.receive(status(ready='03'),clock())
            p.enable_axis(2)
            self.assertTrue(p.preparation.active)
            self.assertFalse(any('UX' in x for x in writes))
            p.stop()
            clock.advance(2.)
            p.client.receive(status(ready='01',busy=1),clock())
            p.enable_axis(2)
            self.assertFalse(any('UX' in x for x in writes))
            p.emergency_stop()
            self.assertTrue(any('UX' in x for x in writes))

    def test_recorded_comparison_matches_encoder_counts_and_cannot_mix(self):
        from test_keyboard_drive import FakeClock, gui_app
        from ops_track import read_comparison
        pairs=read_comparison()
        self.assertEqual([(a[-1][1],b[-1][1]) for a,b in pairs],
                         [(1558,596),(1782,644),(1712,526),(1714,620)])
        clock=FakeClock()
        with gui_app(clock) as app:
            p=app.track
            p.compare()
            clock.advance(.5);p.update(None,False)
            key=p._key
            self.assertTrue(p.comparison)
            p._pause(None);p.update(None,False)
            paused=p._key
            clock.advance(.5);p.update(None,False)
            self.assertEqual(paused,p._key)
            p._seek(SimpleNamespace(x=p.WIDTH));p.update(None,False)
            self.assertNotEqual(key,p._key)
            self.assertTrue(any('64.7' in p.header.itemcget(i,'text') for i in p.header.find_all()))
            self.assertIsNone(app.ctrl)
            self.assertFalse(p.trace.points)
            p.manual((),'',False)
            self.assertFalse(p.comparison)
            p.compare()
            self.assertFalse(p.comparison)
            p.update(None,False);p.compare()
            p.history()
            self.assertFalse(p.comparison)
            self.assertTrue(p.playback)

    def test_manual_chart_batches_lines_but_preserves_telemetry_gap(self):
        from test_keyboard_drive import FakeClock, gui_app
        clock = FakeClock()
        with gui_app(clock) as app:
            samples = tuple((clock()-dt, 11, 10) for dt in
                            (1.2, 1.1, 1., .9, .8, .7, .3, .2, .1, .0))
            app.track.manual((('LF',2,False,samples,0),),'同步',True)
            plot = app.track.plot
            curves = [plot.coords(i) for i in plot.find_all()
                      if plot.type(i)=='line' and len(plot.coords(i))>4]
            # Each channel has two paths. Never connect across missing data.
            self.assertEqual(sorted(map(len,curves)),[8,8,12,12])
            self.assertLess(max(c[-2] for c in curves if len(c)==12),
                            min(c[0] for c in curves if len(c)==8))

    def test_validated_chart_is_read_only_and_returns_to_replay(self):
        from test_keyboard_drive import FakeClock, gui_app
        clock=FakeClock()
        with gui_app(clock) as app:
            rows=tuple((w,i,rev,((999.8,6,5),(999.9,7,6),(999.95,0,'FE')),1)
                       for w,i,rev in [('LF',2,0),('RF',3,1),('LR',1,0),('RR',4,1)])
            app.track.manual(rows,'同步起步',True)
            self.assertIsNone(app.track.playback)
            self.assertFalse(app.track.trace.points)
            self.assertGreater(len(app.track.plot.find_all()),15)
            app.track.update(None,False)
            app.track.demo()
            self.assertTrue(app.track.playback)

    def test_fault_preempts_single_wheel_and_flushes_once_on_disconnect(self):
        from test_keyboard_drive import FakeClock, gui_app, make_ctrl, feed_healthy
        from test_parallel_client import status
        clock=FakeClock()
        with gui_app(clock) as app:
            br,ctrl=make_ctrl()
            writes=[];br._write=writes.append
            records=[];app.archive_mechanism_fault=records.append
            app.bridge=br;app.ctrl=ctrl;app.fault_archive_live=True
            br.encoder_v1=True;br.ops_v2=False;br.encoder_link=EncoderLink()
            br.encoder_link.accept(en(br.encoder_link,10))
            feed_healthy(ctrl)
            app.test_one("LF");app._drive()
            self.assertIsNotNone(app.test_wheel)
            self.assertTrue(any(app.speeds.values()))
            br.mechanism_status=(clock(),status(fault=1))
            app.mechanisms.tick()
            self.assertIsNone(app.test_wheel)
            self.assertFalse(any(app.speeds.values()))
            self.assertEqual({i for i,f in br.frames if f==x42s.FRAME_STOP},{1,2,3,4})
            self.assertFalse(records)
            app.disconnect()
            app.mechanisms.tick()
            self.assertEqual(len(records),1)
            self.assertIsNone(records[0]["cause"])
            self.assertEqual(records[0]["status"]["fault"],1)
            self.assertFalse(any("UR" in x for x in writes))

    def test_disconnect_archives_diagnostics_already_received_after_last_poll(self):
        from test_keyboard_drive import FakeClock, gui_app, make_ctrl, feed_healthy
        from test_parallel_client import status
        clock=FakeClock()
        with gui_app(clock) as app:
            br,ctrl=make_ctrl()
            writes=[];br._write=writes.append
            records=[];app.archive_mechanism_fault=records.append
            app.bridge=br;app.ctrl=ctrl;app.fault_archive_live=True
            br.encoder_v1=True;br.ops_v2=False;br.encoder_link=EncoderLink()
            br.encoder_link.accept(en(br.encoder_link,10))
            feed_healthy(ctrl)
            br.mechanism_status=(clock(),status(fault=1))
            app.mechanisms.tick()
            clock.advance(.013)
            br.mechanism_fault=(clock(),"UF,source=APP,reason=PORT_FAULT,axis=255,at=49431")
            clock.advance(.039)
            br.mechanism_diagnostics=(clock(),"UT,pf=0,cf=0,ys=10,yf=3,yreg=60,yraw=1100880512,ybus=19762,yuv=15000")
            clock.advance(.6)
            n=len(writes)
            app.disconnect()
            app.mechanisms.tick()
            self.assertEqual(len(records),1)
            self.assertEqual(records[0]["cause"],br.mechanism_fault[1])
            self.assertEqual(records[0]["diagnostics"],br.mechanism_diagnostics[1])
            self.assertIn("19.763",records[0]["summary"])
            self.assertIn("20.000",records[0]["summary"])
            self.assertFalse(any(c.startswith(("UF?","UT","UR","UB","UV")) for c in writes[n:]))

    def test_actual_archive_sink_writes_json_without_a_bridge(self):
        import tempfile,json
        from pathlib import Path
        from test_keyboard_drive import FakeClock,gui_app
        with tempfile.TemporaryDirectory() as tmp,gui_app(FakeClock()) as app:
            row={'observed':1.25,'status':{'fault':1},'wheels':{'1':[(.01,1,2)]},
                 'summary':'超速','cause':'UF,source=APP','diagnostics':'UT,fr=1'}
            with patch('keyboard_drive.RECORDING_ROOT',Path(tmp)):
                thread=app.archive_mechanism_fault(row)
                thread.join(2)
                self.assertFalse(thread.is_alive())
                records=(Path(tmp)/'mechanism_faults.jsonl').read_text(encoding='utf8').splitlines()
                self.assertEqual(len(records),1)
                item=json.loads(records[0])
                self.assertEqual(item['wheels']['1'],[[.01,1,2]])
                self.assertEqual(item['summary'],'超速')
                self.assertIsNone(app.bridge)

    def test_unbound_controller_cannot_start_manual_wheels(self):
        from test_keyboard_drive import make_ctrl
        br,ctrl=make_ctrl()
        br.encoder_v1=True;br.ops_v2=False
        self.assertFalse(ctrl.set_targets({1:10}))
        self.assertFalse(br.speed_frames())


if __name__=='__main__':unittest.main()
