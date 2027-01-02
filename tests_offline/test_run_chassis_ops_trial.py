"""No hardware. Test the controller against the existing independent plant."""
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'tools'), str(ROOT / 'tests_offline')]
import run_chassis_ops_trial as t
from test_ops_navigator import PlantSim


def simulate(name, distance, rpm, stalled=False):
    sim = PlantSim(bias=0., stalled=stalled)
    leg = t.Leg(name, distance, rpm, sim._snapshot[1])
    records = []
    with patch('time.monotonic', side_effect=lambda: sim.now):
        for _ in range(800):
            targets = leg.step(sim.now, sim.bridge, sim.motors, sim._snapshot[1],
                               lambda _, data: records.append(data) is None)
            sim.cmd = {w: targets[i] * (-1 if t.CFG.reverse[w] else 1)
                       for w, i in t.drive.WHEEL_ID.items()}
            if leg.runner.phase == 'done':
                return leg, records
            sim.advance(.02)
    raise AssertionError(name)


class TrialTest(unittest.TestCase):
    def test_select_only_whole_pairs(self):
        self.assertEqual(t.select_pairs(['4', '3B']), t.PAIRS[3:])
        self.assertEqual(t.required_clearance(t.select_pairs(['1'])), (600, 0, 0, 0))
        for groups in ([], ['1','1'], ['3'], ['forward']):
            with self.assertRaises(ValueError):
                t.select_pairs(groups)
        with patch.object(t, 'live') as run, patch('builtins.print'):
            t.main(['--groups', '3B', '--live', '--clear-mm', '700', '100', '600', '400'])
            self.assertEqual(run.call_args.kwargs['groups'], ['3B'])

    def test_actual_id2_spikes_survive_a_later_good_reply(self):
        for frame, mv in [('246E566B', 28246), ('2489AA6B', 35242)]:
            b = SimpleNamespace(ignore_can2=True, wheel_trip=None)
            c = t.x42s.MotorController.__new__(t.x42s.MotorController)
            c.bridge = b
            c.motors = {2: t.x42s.MotorState(2)}
            for raw in ('2451CB6B', frame, '2451CB6B'):
                c._on_frame(0x200, bytes.fromhex(raw))
            self.assertEqual(c.motors[2].bus_sample[1], 20939)
            self.assertEqual(b.wheel_trip, f'ID2 轮端电压异常 {mv} mV')
            self.assertEqual(t.ops_guard.startup(SimpleNamespace(
                ignore_can2=True, encoder_v1=True, ops50=True, wheel_trip=b.wheel_trip))[0],
                b.wheel_trip)

    def test_probe_cannot_start_even_on_clean_board(self):
        board = SimpleNamespace(device='COM9', vid=0xfaed, pid=0x4873, serial_number='6AC6ADF0')
        with patch.object(t, 'check_hardware_gate'), patch.object(t, 'comports', return_value=[board]), \
                patch.object(t, 'SessionRecorder'), patch.object(t.x42s, 'SlcanBridge') as bridge, \
                patch.object(t.x42s, 'MotorController') as controller:
            b = bridge.return_value
            b._command.side_effect = ['V1013', 'LENC1OPS50']
            t.SessionRecorder.return_value.snapshot.return_value = dict(complete=True, dropped=0)
            with patch('builtins.print'):
                t.live(None, probe_only=True)
            b.probe_lift_trace.assert_called_once()
            b.open_channel.assert_not_called()
            controller.assert_not_called()
            b.send.assert_not_called()
            b.close.assert_called_once_with(verify_closed=True)

    def test_close_requires_flags_even_if_no_channel_opened(self):
        for flag in ['00000001', '00000003']:
            b = t.x42s.SlcanBridge.__new__(t.x42s.SlcanBridge)
            b._reader = Mock()
            b.ser = Mock()
            b._command = Mock(side_effect=['', 'E,FLAGS='+flag])
            if flag == '00000001':
                t.shutdown(b, None, False)
            else:
                with self.assertRaisesRegex(RuntimeError, '关桥'):
                    t.shutdown(b, None, False)
            self.assertEqual([c.args[0] for c in b._command.call_args_list], ['C', 'E'])
            b.ser.close.assert_called_once()

    def test_link_loss_or_worker_failure_cannot_advance(self):
        for attr, value in (('alive', False), ('errors', 1), ('ops_trip', True),
                            ('wheel_timeout', True), ('wheel_trip', 'ID3 轮速 86 RPM 超限')):
            b = SimpleNamespace(alive=True, errors=0, ops_trip=False, wheel_timeout=False,
                                wheel_trip=None, poll_ops=Mock())
            setattr(b, attr, value)
            c = Mock(worker_fault=None)
            trial = t.Trial(b, c, Mock(), [1000]*4)
            with patch.object(t, 'check_hardware_gate'), self.assertRaises(RuntimeError):
                trial.run()
            c.enable.assert_not_called()
            c.set_targets.assert_not_called()
            b.poll_ops.assert_not_called()

    def test_motor_worker_does_not_compete_for_pose_tokens(self):
        b = Mock(encoder_v1=True, ops_v2=False, alive=True)
        with patch('threading.Thread'), patch('time.sleep'):
            c = t.x42s.MotorController(b, t.IDS, external_poll=True)
            b.keepalive.side_effect = lambda: setattr(c, '_running', False)
            c._loop()
        b.poll_ops.assert_not_called()
        b.request_telemetry.assert_not_called()
        self.assertTrue(any(a.args[1] == t.x42s.frame_read(0x36) for a in b.send.call_args_list))

    def test_full_session_at_25_hz_with_50_hz_poses(self):
        sim = PlantSim(bias=0.)
        b = sim.bridge
        b.ignore_can2, b.errors, b.wheel_trip, b.axis_watch = True, 0, None, None
        b.poll_ops = Mock()
        c = SimpleNamespace(worker_fault=None, motors=sim.motors, enable=Mock(),
                            feed=Mock(), drive_issue=lambda: None)
        log = Mock()
        log.snapshot.return_value = {'dropped': 0}
        seen = []

        def targets(data, sampled_at):
            self.assertTrue(c.ops_guard.sample_input(sampled_at, any(data.values())))
            sim.cmd = {w: data[i] * (-1 if t.CFG.reverse[w] else 1)
                       for w, i in t.drive.WHEEL_ID.items()}

        def sleep(sec):
            if sec < .01:  # inter-enable pacing, not a control tick
                return
            for _ in range(2):
                sim.advance(.02)
                # Fresh LG session needs a complete 3000 ms quiet block
                # before row[14] can become 2. No early wheel enables.
                if sim.now < 13.1:
                    c.enable.assert_not_called()
                    stamp, pose = sim._snapshot
                    sim._snapshot = stamp, pose[:14] + (0,) + pose[15:]
                for m in sim.motors.values():
                    m.bus_sample = (sim.now, 22400)
                    m.recent_speed = (*getattr(m, 'recent_speed', ())[-30:],
                                      (sim.now, m.target_rpm, m.rpm))

        def record(kind, data):
            if kind == 'trial_result':
                seen.append(data['leg'])
            return True

        log.record = record
        c.set_targets = targets
        sleep(.04)
        with patch('time.monotonic', side_effect=lambda: sim.now), patch('time.sleep', sleep), \
                patch.object(t, 'check_hardware_gate'), patch('builtins.print'):
            t.Trial(b, c, log, [1000]*4).run()
        self.assertEqual(seen, [n for pair in t.PAIRS for n in pair[:2]])
        self.assertEqual(c.enable.call_count, 4)
        c.feed.assert_called_with(.110)
        self.assertTrue(sim.stopped)

    def test_dry_run_and_limits_before_serial(self):
        with patch.object(t.x42s, 'SlcanBridge') as port, patch.object(t, 'comports') as ports:
            with patch('builtins.print'):
                t.main([])
            for space in (None, (600, 0, 500, 0), (700, 100, 550, 300),
                          (700, 100, 550, float('nan'))):
                with self.assertRaises(ValueError):
                    t.live(space)
            with patch.object(t, 'check_hardware_gate', side_effect=RuntimeError('locked')):
                with self.assertRaisesRegex(RuntimeError, 'locked'):
                    t.live([1000]*4)
            ports.assert_not_called()
            port.assert_not_called()
        f, b, l, r = t.required_clearance()
        self.assertEqual(f+b, 600)
        self.assertAlmostEqual(l+r, 782.8427, places=3)

    def test_latched_diagnostic_before_enable(self):
        b = t.x42s.SlcanBridge.__new__(t.x42s.SlcanBridge)
        b.send = Mock()
        b._command = Mock(side_effect=['V1013', 'LENC1OPS50',
            'UL,ok=1,id=0,run=0,why=0,total=0,event=0,tx=0,rx=0,esr=09000020,at=1799630,3B25'])
        with self.assertRaisesRegex(ValueError, '09000020'):
            t.check_diag(b)
        self.assertFalse(b._checking_ul)
        b.send.assert_not_called()

    def test_mandatory_voltage(self):
        motors = {i: SimpleNamespace(bus_sample=None) for i in t.IDS}
        self.assertTrue(t.voltage_issue(motors))
        with patch('time.monotonic', return_value=10):
            for m in motors.values():
                m.bus_sample = (9., 20000)
            self.assertFalse(t.voltage_issue(motors))
            for sample in (None, (8.5, 25000), (9., 19999), (9., 28001)):
                motors[4].bus_sample = sample
                self.assertTrue(t.voltage_issue(motors))

    def test_trajectory_and_tail(self):
        for out, back, d, rpm in t.PAIRS:
            for name in (out, back):
                with self.subTest(name=name):
                    leg, records = simulate(name, d, rpm)
                    self.assertGreaterEqual(leg.runner.settled['coast_sec'], .45)
                    self.assertTrue(any(r['phase'] == 'settling' for r in records))
                    self.assertFalse(any(records[-1]['output'].values()))
                    self.assertLess(leg.peak, 26)
                    self.assertLessEqual(max(abs(v) for r in records for v in r['output'].values()), rpm)
                    if d == 400:
                        self.assertIsNotNone(leg.worst)
                        self.assertAlmostEqual(leg.worst['traction_ratio'],
                            leg.worst['ground_mm_s']/leg.worst['theoretical_mm_s'])

    def test_stall_stops(self):
        with self.assertRaisesRegex(RuntimeError, '推进|空转'):
            simulate('forward_left', 400, 72, stalled=True)
        with self.assertRaisesRegex(RuntimeError, '航向推进'):
            simulate('turn+', 90, 28, stalled=True)

    def test_braking_bounds_are_strict(self):
        for i, value in ((4, -2600), (6, 2450)):
            sim = PlantSim()
            row = list(sim._snapshot[1])
            leg = t.Leg('forward', 600, 80, row.copy())
            row[i] = value
            leg.runner.phase = 'settling'
            leg.runner.step = Mock(return_value=(None, dict.fromkeys(t.drive.WHEELS, 0)))
            with self.assertRaisesRegex(RuntimeError, '超限'):
                leg.step(sim.now, sim.bridge, sim.motors, row, Mock(return_value=True))

    def test_teardown_keeps_going_on_partial_failure(self):
        b, c = Mock(), Mock()
        order = Mock()
        order.attach_mock(b.send, 'send')
        order.attach_mock(c.close, 'close')
        b.send.side_effect = [OSError('wire')] + [None]*11
        with self.assertRaisesRegex(RuntimeError, 'wire'):
            t.shutdown(b, c, True)
        self.assertEqual([a.args for a in b.send.call_args_list],
                         [(i << 8, frame) for frame in (t.x42s.frame_speed(0, 10), t.x42s.FRAME_STOP,
                          t.x42s.frame_enable(False)) for i in t.IDS])
        c.close.assert_called_once()
        self.assertEqual([call[0] for call in order.mock_calls], ['send']*8+['close']+['send']*4)
        b.close.assert_called_once()


if __name__ == '__main__':
    unittest.main()
