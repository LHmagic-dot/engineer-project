"""Recording tests use fake serial traffic and temporary D-drive files only."""
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest import mock

from sensor_log import SessionRecorder, marker_payload
from sensor_log_export import export_session
from test_sensor_view import PACKET


class RecordingTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory(dir=str(Path(__file__).resolve().parents[1]/'cmake-build-debug'))
        self.root=Path(self.tmp.name)
        self.recorders=[]

    def tearDown(self):
        for r in self.recorders:
            r.stop('test_cleanup');r.wait(3)
        self.tmp.cleanup()

    def test_race_controller_sources_are_recorded(self):
        from sensor_log import session_metadata
        import hashlib
        root=Path(__file__).resolve().parents[1]
        source=session_metadata(root,'FAKE',{},False)['source_sha256']
        for module in ('race_line','race_session','race_observation','traction_control'):
            key=f'pc_remote/{module}.py'
            self.assertEqual(source[key],hashlib.sha256((root/key).read_bytes()).hexdigest())

    def test_race_summary_never_transfers_a_result_to_a_later_segment(self):
        import sys
        with mock.patch.object(sys,'path',[str(Path(__file__).resolve().parents[1]/'ops')]+sys.path):
            from line_report import analyze
        events=[]
        def add(kind,**payload):
            events.append(json.dumps(dict(host_monotonic_ns=len(events)*1000000,kind=kind,payload=payload)))
        def begin(i):
            add('line_sample',row=[0,20*i],line=dict(run=i,keys='W',phase='行驶',cross=1.,
                along=700.,raw=0,origin=[0,0],end=[70000,-100]),trim=1,motors=[[x,None,None,0] for x in range(1,5)])
        begin(1)
        add('race_settled',run=1,distance_stop=True,along=799.6,cross=2.,yaw=-.1,along_error=-.4,coast_sec=.66)
        add('race_stop',run=None,reason='manual lock after stop')
        begin(2)
        add('race_stop',run=2,reason='speed')
        begin(3)
        path=self.root/'events.jsonl'
        path.write_text('\n'.join(events)+'\n',encoding='utf8')
        first,second,third=analyze(path)[0]
        self.assertEqual(first['settled_along'],799.6)
        self.assertEqual(first['along'],700.)
        self.assertEqual(first['along_error'],-.4)
        self.assertEqual(second['race_stop'],'speed')
        self.assertIsNone(second['settled_along'])
        self.assertIsNone(third['distance_stop'])
        self.assertIsNone(third['race_stop'])

    def recorder(self, **kwargs):
        r=SessionRecorder(self.root, {'data_origin':'offline_test','port':'FAKE','drive_config':{}}, **kwargs)
        self.recorders.append(r)
        return r

    def events(self,r):
        self.assertTrue(r.wait(3))
        return [json.loads(line) for line in r.path.read_text(encoding='utf-8').splitlines()]

    def test_roundtrip_provenance_order_and_stop(self):
        r=self.recorder()
        self.assertTrue(r.record('rx_line',{'line':PACKET},host_ns=1234567))
        self.assertTrue(r.record('marker',marker_payload('forward','start','','','begin')))
        r.stop('operator_stop')
        rows=self.events(r)
        self.assertEqual(rows[0]['kind'],'session_start')
        self.assertEqual(rows[0]['payload']['data_origin'],'offline_test')
        self.assertEqual(rows[1]['host_monotonic_ns'],1234567)
        self.assertEqual([x['seq'] for x in rows],list(range(len(rows))))
        self.assertEqual(rows[-1]['kind'],'session_end')
        self.assertEqual(rows[-1]['payload']['reason'],'operator_stop')
        self.assertTrue(r.snapshot()['complete'])
        self.assertFalse(r.record('rx_line',{'line':'too late'}))
        json.loads((r.directory/'status.json').read_text(encoding='utf-8'))

    def test_full_queue_never_waits_for_disk(self):
        gate=threading.Event();entered=threading.Event()
        original=SessionRecorder._write_line
        def blocked(rec, stream, value):
            entered.set();gate.wait(2);return original(rec,stream,value)
        with mock.patch.object(SessionRecorder,'_write_line',blocked):
            r=self.recorder(queue_size=2)
            self.assertTrue(entered.wait(1))
            t=time.monotonic()
            results=[r.record('rx_line',{'line':str(i)}) for i in range(10)]
            elapsed=time.monotonic()-t
            self.assertLess(elapsed,.2)
            self.assertEqual(sum(results),2)
            self.assertEqual(r.snapshot()['dropped'],8)
            r.stop('full');gate.set();rows=self.events(r)
        self.assertEqual(rows[-1]['payload']['dropped'],8)
        self.assertEqual(r.snapshot()['written'],2)

    def test_disk_failure_is_visible_and_does_not_raise_on_record(self):
        with mock.patch.object(SessionRecorder,'_write_line',side_effect=OSError('disk full')):
            r=self.recorder();self.assertTrue(r.wait(2))
        self.assertIn('disk full',r.snapshot()['error'])
        self.assertFalse(r.snapshot()['complete'])
        self.assertFalse(r.record('rx_line',{'line':'cannot write'}))

    def test_multiple_producers_and_isolated_sessions(self):
        a=self.recorder();b=self.recorder()
        self.assertNotEqual(a.directory,b.directory)
        threads=[threading.Thread(target=lambda k=k:[a.record('test',{'producer':k,'i':i}) for i in range(50)]) for k in range(3)]
        for t in threads:t.start()
        for t in threads:t.join()
        a.stop('done');rows=self.events(a)
        self.assertEqual(len([x for x in rows if x['kind']=='test']),150)
        self.assertEqual(len({x['seq'] for x in rows}),len(rows))

    def test_marker_numbers_are_explicit_optional_and_finite(self):
        p=marker_payload('forward','end','1000','90','尺量')
        self.assertEqual(p['reference_distance_mm'],1000.)
        self.assertEqual(p['reference_yaw_deg'],90.)
        self.assertEqual(p['reference_origin'],'operator_reported_not_verified')
        blank=marker_payload('static','start','','','')
        self.assertIsNone(blank['reference_distance_mm'])
        for v in ['nan','inf','x']:
            with self.assertRaises(ValueError):marker_payload('forward','end',v,'','')
        with self.assertRaises(ValueError):marker_payload('not_a_case','start','','','')

    def test_passive_bridge_hooks_do_not_write_commands(self):
        import x42s
        r=self.recorder();b=x42s.SlcanBridge.__new__(x42s.SlcanBridge)
        b._recorder=None;b._wlock=threading.Lock();b.telemetry=__import__('sensor_view').TelemetryStore()
        b.errors=0;b.on_frame=lambda *args:None
        writes=[]
        class FakeSerial:
            def write(self,data):writes.append(data);return len(data)
        b.ser=FakeSerial();b.attach_recorder(r)
        self.assertEqual(writes,[])
        b._write('V\r');b._handle_line(PACKET);b._handle_line('T0000020073600000100006B')
        b.detach_recorder(r)
        self.assertEqual(writes,[b'V\r'])
        r.stop('done');rows=self.events(r)
        self.assertEqual(len([x for x in rows if x['kind']=='rx_line']),2)
        tx=[x for x in rows if x['kind']=='tx_write']
        self.assertEqual(tx[0]['payload']['accepted_bytes'],2)

    def test_export_does_not_invent_pose_or_accept_corrupt_wheel_feedback(self):
        r=self.recorder()
        r.record('rx_line',{'line':PACKET+' fe=0'})
        r.record('rx_line',{'line':'T0000020073600000100006B'})
        r.record('rx_line',{'line':'T0000030073601000100006B'})
        r.record('rx_line',{'line':'T00000200736000001000000'})
        r.record('marker',marker_payload('forward','end','1000','','尺量'))
        r.stop('done');self.events(r)
        output=self.root/'export';summary=export_session(r.directory,output)
        self.assertEqual(summary['data_origin'],'offline_test')
        self.assertEqual(summary['imu_rows'],1)
        self.assertEqual(summary['wheel_rows'],2)
        self.assertGreaterEqual(summary['invalid_can_frames'],1)
        self.assertFalse(summary['position_accuracy_validated'])
        import csv
        with (output/'wheels.csv').open(encoding='utf-8',newline='') as stream:rows=list(csv.DictReader(stream))
        self.assertEqual([int(x['encoder_counts']) for x in rows],[65536,-65536])
        with (output/'imu.csv').open(encoding='utf-8',newline='') as stream:row=next(csv.DictReader(stream))
        self.assertAlmostEqual(float(row['ax_g']),-.045)
        self.assertAlmostEqual(float(row['gz_rad_s']),1.)
        with self.assertRaises(FileExistsError):export_session(r.directory,output)

    def test_early_status_queries_appear_in_both_live_and_exported_reports(self):
        r = self.recorder()
        r.record("control_state", dict(profile="EN1", axis_request=[650,130,130]))
        for item in ("query","compact","query","status","query","timeout","unknown"):
            r.record("axis_receipt", dict(event=item, token=1, seq=2, wait_ms=85))
        r.stop()
        self.events(r)
        live = r.snapshot()["linked"]
        self.assertEqual(live["receipt_checks"],
                         {"query":3,"compact":1,"status":1,"timeout":1})
        self.assertEqual(export_session(r.directory,self.root/"receipts")["linked"],live)

    def test_measured_timing_is_advisory_and_exported_separately(self):
        import csv
        r = self.recorder()
        r.record("control_state", dict(profile="EN1", axis_request=[650,130,130]))
        for axis, risk, waited in (("J",True,294), ("K",True,None), ("J",False,None)):
            r.record("reversal_timing", dict(axis=axis, risk=risk, hold_ms=557,
                                           gap_ms=67, last_wait_ms=waited))
        for axis, risk, gap in (("JK",True,50), ("X",True,20), ("K",1,55), ("L",True,-1)):
            r.record("reversal_timing", dict(axis=axis, risk=risk, gap_ms=gap, hold_ms=440))
        r.stop()
        self.events(r)
        live = r.snapshot()["linked"]
        self.assertEqual(live["reversal_timing"],
                         {"observed":[2,1,0], "short":[1,1,0], "late_j":1})
        self.assertEqual(live["stop_events"], 0)
        self.assertEqual(live["faults"], 0)
        self.assertEqual(live["direction_changes"], [0,0,0])
        output = self.root / "timing"
        self.assertEqual(export_session(r.directory,output)["linked"],live)
        with (output/"commands.csv").open(encoding="utf-8",newline="") as stream:
            self.assertEqual(sum(row["kind"]=="reversal_timing" for row in csv.DictReader(stream)),7)

    def test_wheel_recheck_tracks_missing_ids_not_the_number_of_frames_or_success(self):
        import csv
        r = self.recorder()
        r.record("control_state", dict(profile="EN1", axis_request=[650,130,130]))
        r.record("wheel_recheck", dict(position_missing=[3],status_missing=[2,3],interval_ms=101))
        r.record("wheel_recheck", dict(position_missing=[1,4],status_missing=[],interval_ms=104))
        r.record("wheel_recheck", dict(position_missing=[],status_missing=[1],interval_ms=108))
        r.record("axis_receipt", dict(event="query",token=2,seq=13,wait_ms=48))
        # Malformed payloads in an offline import are not valid read events.
        for invalid in (None, [], [1,1], [False], [5], [[2]]):
            r.record("wheel_recheck", dict(position_missing=invalid,status_missing=[]))
        r.stop()
        self.events(r)
        live = r.snapshot()["linked"]
        self.assertEqual(live["wheel_rechecks"],
                         {"cycles":3,"position_batches":2,"status_reads":3,
                          "position_by_id":[1,0,1,1],"status_by_id":[1,1,1,0]})
        output = self.root / "checks"
        self.assertEqual(export_session(r.directory,output)["linked"],live)
        with (output/"commands.csv").open(encoding="utf-8",newline="") as stream:
            kinds=[row["kind"] for row in csv.DictReader(stream)]
        self.assertEqual(kinds.count("wheel_recheck"),9)
        self.assertIn("axis_receipt",kinds)

    def test_en1_summary_retains_writer_refusals_and_fault_records(self):
        import csv
        r = self.recorder()
        state = dict(profile='EN1', armed=True, axis_request=[650,130,130],
                     axis_sent=[650,0,0], axis_ack_pending=True, axis_release_required=False)
        r.record('control_state', state)
        r.record('control_state', {**state, 'axis_sent':[650,130,0]})
        r.record('control_state', {**state, 'axis_sent':[650,130,130]})
        r.record('control_state', {**state, 'axis_ack_pending':False, 'axis_release_required':True})
        r.record('control_state', {**state, 'axis_ack_pending':False, 'axis_release_required':True})
        for line in ('UBH', 'UV000000020001+028A+0082+0082',
                     'UV000000020002+0000+0000+0000', 'UV000000020003-028A+0082-0082',
                     'US', 'UBH', 'UV000000030001+028A-0082+0082'):
            r.record('tx_write', {'ascii':line+'\r', 'accepted_bytes':len(line)+1})
        r.record('operator_action', {'action':'emergency_stop', 'reason':'手动锁定整车'})
        r.record('tx_blocked', {'ascii':'UBH\r', 'reason':'方向不允许'})
        r.record('operator_action', {'action':'emergency_stop', 'reason':'驾驶锁定'})
        r.record('mechanism_fault', {'summary':'升降 ID5 就绪反馈丢失'})
        r.stop()
        self.events(r)
        live = r.snapshot()['linked']
        self.assertEqual(live['vectors'], 4)
        self.assertEqual(live['direction_changes'], [1,0,1])
        self.assertEqual(live['changed_while_pending'], 1)
        self.assertEqual(live['release_prompts'], 1)
        self.assertEqual(live['blocked'], 1)
        self.assertEqual(live['stop_events'], 1)
        self.assertEqual(live['manual_locks'], 1)
        self.assertEqual(live['faults'], 1)
        self.assertEqual(live['first_alert'], '方向不允许')
        self.assertEqual(live['first_fault'], '升降 ID5 就绪反馈丢失')
        status = json.loads((r.directory/'status.json').read_text('utf-8'))
        exported = export_session(r.directory, self.root/'diagnostic')
        self.assertEqual(status['linked'], live)
        self.assertEqual(exported['linked'], live)
        with (self.root/'diagnostic'/'commands.csv').open(encoding='utf-8', newline='') as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual([s['kind'] for s in rows[-3:]],
                         ['tx_blocked','operator_action','mechanism_fault'])
        self.assertEqual(json.loads(rows[-3]['payload_json'])['reason'], '方向不允许')

    def test_en1_summary_ignores_unproven_vectors_and_other_profiles(self):
        for profile in ('OP2', 'EN1'):
            with self.subTest(profile=profile):
                r = self.recorder()
                r.record('control_state', {'profile':profile, 'axis_request':[0,0,0]})
                r.record('tx_write', {'ascii':'UV000000020001+028A+0082+0082\r','accepted_bytes':4})
                r.record('tx_write', {'ascii':'UV-bad\r', 'accepted_bytes':7})
                r.record('tx_error', {'error':'write failed'})
                r.record('rx_overflow', {'limit_bytes':1024})
                r.stop()
                self.events(r)
                self.assertTrue(r.snapshot()['complete'])
                if profile == 'OP2':
                    self.assertIsNone(r.snapshot().get('linked'))
                else:
                    diag = r.snapshot()['linked']
                    self.assertEqual(diag['vectors'], 0)
                    self.assertEqual(diag['write_errors'], 1)
                    self.assertEqual(diag['overflows'], 1)
                    self.assertEqual(diag['first_alert'], 'write failed')

    def test_linked_summary_reported_once_after_lock(self):
        from types import SimpleNamespace
        from keyboard_drive import App
        r = self.recorder()
        r.record('control_state', {'profile':'EN1','axis_request':[0,0,0]})
        r.record('tx_blocked', {'reason':'写入前已超时'})
        r.record('wheel_recheck', dict(position_missing=[2],status_missing=[4],interval_ms=100))
        r.record('mechanism_fault', {'summary':'回转故障'})
        r.stop()
        self.events(r)
        logs = []
        app = SimpleNamespace(recorder=r, btn_record=mock.Mock(), lbl_record=mock.Mock(),
                              log=logs.append, armed=True, test_wheel=None)
        App._refresh_recording(app)
        self.assertEqual(logs, [])
        app.armed = False
        App._refresh_recording(app)
        App._refresh_recording(app)
        self.assertEqual(len(logs), 1)
        self.assertIn('写入前已超时', logs[0])
        self.assertIn('回转故障', logs[0])
        self.assertIn('轮反馈补读 1 轮', logs[0])

    def test_logger_exception_cannot_break_transport(self):
        import x42s
        b=x42s.SlcanBridge.__new__(x42s.SlcanBridge);b._wlock=threading.Lock()
        class BadRecorder:
            def record(self,*a,**kw):raise OSError('broken logger')
        class Serial:
            def write(self,data):return len(data)
        b._recorder=BadRecorder();b.ser=Serial();b._write('\r')
        self.assertGreater(b.recording_errors,0)

    def test_gui_recording_and_markers_never_change_motor_targets(self):
        import tkinter as tk
        import keyboard_drive as kd
        from test_keyboard_drive import make_ctrl, FakeClock, fake_monotonic, feed_healthy
        from sensor_view import TelemetryStore
        root=tk.Tk();root.withdraw();ctrl=None;clock=FakeClock()
        # Exercise real default loading in an isolated D-drive fixture. The
        # operator's saved gear settings must not change this test's target.
        with mock.patch.object(kd,'CONFIG_PATH',self.root/'offline_drive.json'), mock.patch.object(kd,'RECORDING_ROOT',self.root), mock.patch.object(kd,'session_metadata',return_value={'data_origin':'offline_test','port':'FAKE'}), fake_monotonic(clock):
            try:
                app=kd.App(root);bridge,ctrl=make_ctrl()
                bridge.sensor_supported=True;bridge.port_name='FAKE';bridge.telemetry=TelemetryStore()
                bridge.attach_recorder=lambda r:setattr(bridge,'recorder',r)
                bridge.detach_recorder=lambda r:setattr(bridge,'recorder',None)
                app.bridge,app.ctrl=bridge,ctrl
                app.keys.actions=lambda:set();app.keys.focused=lambda:True
                app.toggle_recording();r=app.recorder;self.recorders.append(r)
                self.assertEqual(bridge.frames,[])
                bridge.telemetry.accept(PACKET+' fe=0')
                r.record('rx_line',{'line':PACKET+' fe=0'})
                app.var_case.set('前进');app.var_phase.set('起点');app.add_marker()
                feed_healthy(ctrl)
                app.toggle_arm();self.assertTrue(app.armed)
                app.keys.actions=lambda:{'forward'}
                bridge.clear();app.tick()
                for _ in range(30):
                    clock.advance(.04);feed_healthy(ctrl);app.tick()
                self.assertEqual(dict(bridge.speed_frames()),{2:40,3:-40,1:40,4:-40})
                before=list(bridge.frames)
                app.var_phase.set('终点');app.var_distance.set('1000');app.add_marker()
                self.assertEqual(bridge.frames,before)
                app.var_distance.set('nan');app.add_marker()
                self.assertEqual(bridge.frames,before)
                app.toggle_recording();self.assertEqual(bridge.frames,before)
                rows=self.events(r)
                marks=[x for x in rows if x['kind']=='marker']
                self.assertEqual(len(marks),2)
                self.assertEqual(marks[-1]['payload']['reference_distance_mm'],1000.)
                self.assertTrue(any(x['kind']=='control_state' for x in rows))
                app.emergency_stop();self.assertFalse(app.armed)
                self.assertEqual(sorted(mid for mid,d in bridge.frames if d[:2]==b'\xfe\x98'),[1,2,3,4])
                root.update_idletasks()
                self.assertLessEqual(root.winfo_reqwidth(),1280)
                self.assertLessEqual(root.winfo_reqheight(),740)
            finally:
                if ctrl is not None:ctrl._running=False;ctrl._thread.join(timeout=1)
                root.destroy()

    def test_gui_refuses_start_while_driving_and_stops_on_disconnect(self):
        import tkinter as tk
        import keyboard_drive as kd
        from test_keyboard_drive import make_ctrl
        root=tk.Tk();root.withdraw();ctrl=None
        with mock.patch.object(kd,'RECORDING_ROOT',self.root), mock.patch.object(kd,'session_metadata',return_value={'data_origin':'offline_test','port':'FAKE'}):
            try:
                app=kd.App(root);bridge,ctrl=make_ctrl();bridge.port_name='FAKE';bridge.sensor_supported=True
                bridge.attach_recorder=lambda r:None;bridge.detach_recorder=lambda r:None
                app.bridge,app.ctrl=bridge,ctrl;app.armed=True
                app.toggle_recording();self.assertIsNone(app.recorder)
                app.armed=False;app.toggle_recording();r=app.recorder;self.recorders.append(r)
                app.disconnect();rows=self.events(r)
                self.assertEqual(rows[-1]['payload']['reason'],'disconnect')
                self.assertIsNone(app.bridge)
            finally:
                if ctrl is not None:ctrl._running=False;ctrl._thread.join(timeout=1)
                root.destroy()

    def test_export_truncated_and_invalid_samples_stay_explicit(self):
        r=self.recorder()
        r.record('rx_line',{'line':PACKET.replace('iv=1','iv=0')+' fe=0'})
        r.record('rx_line',{'line':'T000002005350000286B'})
        r.record('rx_line',{'line':'T0000030043C03016B'})
        r.record('marker',marker_payload('static','start','','',''))
        r.stop('done');rows=self.events(r)
        # Emulate a forced termination: no session_end, incomplete last JSON line.
        r.path.write_text('\n'.join(json.dumps(x) for x in rows[:-1])+'\n{"seq":',encoding='utf-8')
        summary=export_session(r.directory,self.root/'incomplete_export')
        self.assertFalse(summary['clean_session_end'])
        self.assertEqual(summary['damaged_json_lines'],1)
        self.assertFalse(summary['capture_complete'])
        import csv
        with (self.root/'incomplete_export'/'imu.csv').open(encoding='utf-8',newline='') as f:imu=list(csv.DictReader(f))
        self.assertEqual(imu[0]['valid'],'0')
        self.assertEqual(imu[0]['ax_g'],'')
        with (self.root/'incomplete_export'/'wheels.csv').open(encoding='utf-8',newline='') as f:wheel=list(csv.DictReader(f))
        self.assertEqual(wheel[0]['motor_rpm'],'40')
        self.assertEqual(wheel[1]['encoder_counts'],'')
        self.assertEqual(wheel[1]['status_h'],'3')
        self.assertEqual(wheel[1]['status_m'],'1')

    def test_export_corrupt_sequence_is_not_a_complete_capture(self):
        r=self.recorder();r.record('rx_line',{'line':PACKET});r.stop('done')
        rows=self.events(r);rows[1]['seq']=99
        r.path.write_text(''.join(json.dumps(x)+'\n' for x in rows),encoding='utf-8')
        summary=export_session(r.directory,self.root/'bad_sequence')
        self.assertGreater(summary['sequence_errors'],0)
        self.assertFalse(summary['capture_complete'])

    def test_status_file_reports_writer_finished(self):
        r=self.recorder();r.stop('done');self.events(r)
        state=json.loads((r.directory/'status.json').read_text(encoding='utf-8'))
        self.assertTrue(state['finished'])

    def test_live_metadata_does_not_claim_device_firmware_is_verified(self):
        from sensor_log import session_metadata
        p=Path(__file__).resolve().parents[1]
        data=session_metadata(p,'FAKE',{'reverse':{'RF':True}},True)
        self.assertEqual(data['data_origin'],'live_serial')
        self.assertFalse(data['geometry_calibrated_by_recording'])
        self.assertIn('local_firmware_candidates_not_device_verified',data)
        self.assertIn('Core/Inc/nav_config.h',data['source_sha256'])
        self.assertIn('Core/Src/encoder_port.c',data['source_sha256'])
        self.assertIn('Core/Src/dm_j4310_yaw_guard.c',data['source_sha256'])
        candidate='validation_link_20261226/priority_release/EN1_linked_release.bin'
        if (p/candidate).is_file():
            self.assertEqual(data['local_firmware_candidates_not_device_verified'][candidate]['bytes'],
                             (p/candidate).stat().st_size)

    def test_export_tracks_timing_and_gyro_without_claiming_sample_rate(self):
        r=self.recorder()
        p=PACKET+' fe=0'
        r.record('rx_line',{'line':p},host_ns=r.started_ns+100000000)
        # Same MCU sample read again; must not look like a new IMU observation.
        r.record('rx_line',{'line':p},host_ns=r.started_ns+300000000)
        p=p.replace('t=1000','t=1200').replace('it=990','it=1190')
        r.record('rx_line',{'line':p},host_ns=r.started_ns+500000000)
        r.stop('done');self.events(r)
        summary=export_session(r.directory,self.root/'timed')
        self.assertEqual(summary['repeated_mcu_sample_timestamps'],1)
        self.assertAlmostEqual(summary['imu_arrival_interval_ms']['mean'],200.)
        self.assertTrue(summary['capture_complete'])

if __name__=='__main__':unittest.main()
