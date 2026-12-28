"""Deterministic PC preparation tests: no serial port, GUI, sleep or motor output."""
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'pc_remote'))
try:
    from extension_prepare import ExtensionPreparation
except ImportError:
    ExtensionPreparation = None


def status(**changes):
    fields = dict(ok=1, ready='00', armed=0, fault=0, axis=255,
                  token='00000000', seq='0000', neg='38', pos='38', busy=0,
                  xhost=1)
    fields.update(changes)
    return 'U,' + ','.join(f'{k}={v}' for k, v in fields.items())


def diagnostics(at=101, **changes):
    fields = dict(pf=0, cf=0, stop='00', sv='03', pv='03', s0=0, s1=0,
                  st0=at, st1=at, pt0=at, pt1=at, z0=2, z1=2,
                  ys=9, yv=1, yvel=0, yrx=at)
    fields.update(changes)
    return 'UT,' + ','.join(f'{k}={v}' for k, v in fields.items())


def config(at=201, **changes):
    fields = dict(axis=2, valid=1, mode=1, open_ma=600, at=at)
    fields.update(changes)
    return 'UC,' + ','.join(f'{k}={v}' for k, v in fields.items())


class Bridge:
    alive = True
    errors = 0

    def __init__(self):
        self.writes = []

    def _write(self, value):
        self.writes.extend(x for x in value.split('\r') if x)


class PreparationTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(ExtensionPreparation, 'nonblocking preparation is missing')
        self.bridge = Bridge()
        self.now = 10.0
        self.prep = ExtensionPreparation(self.bridge._write)

    def reply(self, name, line, advance=.04):
        self.now += advance
        setattr(self.bridge, name, (self.now, line))
        self.prep.tick(self.bridge, self.now)

    def stopped(self, mode_state=0, busy=0):
        self.prep.start(self.bridge, self.now)
        self.reply('mechanism_diagnostics', diagnostics(100))
        self.reply('mechanism_mode', f'UM,state={mode_state}')
        self.reply('mechanism_status', status(busy=busy))

    def zero(self, at=102):
        self.reply('mechanism_status', status())
        self.reply('mechanism_diagnostics', diagnostics(at))

    def configured(self, mode=1):
        self.stopped()
        self.zero()
        self.assertEqual(self.prep.phase, 'config')
        self.reply('mechanism_config', config(mode=mode))
        self.reply('mechanism_status', status())

    def finish(self, info='006B000000', size=2):
        self.reply('mechanism_info', f'UI,axis=2,opcode=26,valid=1,size={size},at=301,hex={info}')
        self.reply('mechanism_status', status())
        self.reply('mechanism_status', status(ready='04'))

    def test_en1_never_pipelines_diagnostics_behind_status(self):
        # Real trace. US at t=0, U + UM at 29 ms. Formerly UT, U?, UQ0,
        # UT, U? could then precede a PE at +37 ms (108 ms to its reply).
        self.bridge.encoder_v1 = True
        self.prep.start(self.bridge,self.now)
        self.assertEqual(self.bridge.writes,['US','UM?'])
        self.reply('mechanism_status',status(ready='03'),.0244)
        self.reply('mechanism_mode','UM,state=0',.0042)
        self.assertNotIn('UQ0',self.bridge.writes)
        self.prep.tick(self.bridge,self.now+.06)
        self.assertEqual(self.bridge.writes,['US','UM?','UQ0'])
        self.now+=.06
        self.reply('mechanism_status',status(busy=1),.022)
        self.now+=.088
        self.prep.tick(self.bridge,self.now)
        self.assertEqual(self.bridge.writes[-1],'UT')
        self.assertEqual(self.bridge.writes.count('U?'),0)
        self.reply('mechanism_diagnostics',diagnostics(101),.046)
        self.now+=.054
        self.prep.tick(self.bridge,self.now)
        self.assertEqual(self.bridge.writes[-1],'U?')
        self.reply('mechanism_status',status(),.02)
        self.now+=.09
        self.prep.tick(self.bridge,self.now)
        self.assertEqual(self.bridge.writes[-1],'UT')
        self.reply('mechanism_diagnostics',diagnostics(309),.046)
        self.assertNotIn('UC2',self.bridge.writes)
        self.prep.tick(self.bridge,self.now+.04)
        self.assertEqual(self.prep.phase,'config')
        self.assertEqual(self.bridge.writes[-2:],['UC2','UC?'])

    def test_en1_rejection_cancels_inside_poll_gap(self):
        self.bridge.encoder_v1 = True
        self.prep.start(self.bridge,self.now)
        self.reply('mechanism_rejection',status(ok=0),.01)
        self.assertFalse(self.prep.active)
        self.assertEqual(self.prep.phase,'failed')
        self.assertEqual(self.bridge.writes[-1],'US')

    def test_full_sequence_requires_ack_and_mode_readback(self):
        self.configured()
        self.assertEqual(self.prep.phase, 'mode_ack')
        self.assertIn('UO2', self.bridge.writes)
        self.reply('mechanism_mode', 'UM,state=1')
        self.assertNotIn('UI1A2', self.bridge.writes)
        self.reply('mechanism_mode', 'UM,state=2')
        self.reply('mechanism_config', config(202, mode=0))
        self.finish()
        self.assertEqual(self.prep.phase, 'done')
        essential=[s for s in self.bridge.writes if s in ('US', 'UQ0', 'UC2', 'UO2', 'UI1A2', 'UE2')]
        self.assertEqual(essential, ['US', 'UQ0', 'UC2', 'UO2', 'UC2', 'UI1A2', 'UE2'])
        self.assertFalse(any(s.startswith(('UA', 'UB', 'UJ', 'UH', 'UV', 'T')) for s in self.bridge.writes))

    def test_mode_zero_does_not_write_mode(self):
        self.configured(mode=0)
        self.finish('01006B0000', 3)
        self.assertEqual(self.prep.phase, 'done')
        self.assertNotIn('UO2', self.bridge.writes)

    def test_legacy_firmware_never_prepares(self):
        self.prep.start(self.bridge, self.now)
        self.reply('mechanism_status', status(xhost=0))
        self.assertEqual(self.prep.phase, 'failed')
        self.assertIn('固件', self.prep.message)
        self.assertNotIn('UQ0', self.bridge.writes)

    def test_wrong_current_and_mode_fail(self):
        for change in ({'open_ma':601}, {'mode':2}):
            with self.subTest(change=change):
                self.setUp();self.stopped();self.zero()
                self.reply('mechanism_config', config(**change))
                self.assertEqual(self.prep.phase, 'failed')
                self.assertNotIn('UE2', self.bridge.writes)

    def test_wrong_firmware_or_checksum_fail(self):
        for size, raw in ((2,'026B000000'), (3,'01026B0000'), (2,'006A000000'), (4,'0000006B00')):
            with self.subTest(raw=raw):
                self.setUp();self.configured(mode=0)
                self.finish(raw, size)
                self.assertEqual(self.prep.phase, 'failed')
                self.assertNotIn('UE2', self.bridge.writes)

    def test_missing_mode_ack_cannot_enable(self):
        self.configured()
        self.reply('mechanism_config', config(202, mode=0))
        self.prep.tick(self.bridge, self.now+3)
        self.assertEqual(self.prep.phase, 'failed')
        self.assertNotIn('UI1A2', self.bridge.writes)
        self.assertNotIn('UE2', self.bridge.writes)

    def test_timeout_and_fault_or_rejection_stop(self):
        for field, line in ((None, None), ('mechanism_status',status(fault=1)),
                            ('mechanism_rejection',status(ok=0))):
            with self.subTest(field=field):
                self.setUp();self.prep.start(self.bridge,self.now)
                if field:self.reply(field,line)
                else:self.prep.tick(self.bridge,self.now+4)
                self.assertEqual(self.prep.phase,'failed')
                self.assertEqual(self.bridge.writes[-1],'US')
                self.assertNotIn('UE2',self.bridge.writes)

    def test_cancel_disconnect_and_reconnect_never_resume(self):
        for action in ('cancel','disconnect','reconnect'):
            with self.subTest(action=action):
                self.setUp();self.configured()
                if action=='cancel':self.prep.cancel('已取消')
                elif action=='disconnect':self.bridge.alive=False
                else:self.bridge=Bridge()
                self.reply('mechanism_mode','UM,state=2')
                self.reply('mechanism_config',config(202,mode=0))
                self.finish()
                self.assertFalse(self.prep.active)
                self.assertNotIn('UE2',self.bridge.writes)

    def test_stale_cache_and_unchanged_device_timestamps_do_not_advance(self):
        self.bridge.mechanism_config=(9,config())
        self.stopped()
        self.reply('mechanism_diagnostics',diagnostics(100))
        self.assertEqual(self.prep.phase,'zero')
        self.zero()
        self.assertEqual(self.prep.phase,'config')
        self.reply('mechanism_config',config())
        self.assertEqual(self.prep.phase,'config')
        self.reply('mechanism_config',config(202))
        self.reply('mechanism_status',status())
        self.assertEqual(self.prep.phase,'mode_ack')

    def test_old_local_reply_cannot_advance_even_with_different_device_time(self):
        self.stopped();self.zero()
        self.bridge.mechanism_config=(10,config(999,mode=0))
        self.prep.tick(self.bridge,self.now+.04)
        self.assertEqual(self.prep.phase,'config')
        self.assertNotIn('UE2',self.bridge.writes)

    def test_prior_unverified_mode_is_read_back_before_busy_zero(self):
        self.stopped(mode_state=2,busy=1)
        self.reply('mechanism_diagnostics',diagnostics(102))
        self.assertIn('UC2',self.bridge.writes)
        self.assertNotIn('UQ0',self.bridge.writes)
        self.reply('mechanism_config',config(202,mode=0))
        self.reply('mechanism_status',status())
        self.zero(104)
        self.reply('mechanism_config',config(203,mode=0))
        self.reply('mechanism_status',status(busy=1))
        self.finish()
        self.assertEqual(self.prep.phase,'done')

    def test_typed_queries_are_polled_within_point_one_second(self):
        self.configured()
        before=self.bridge.writes.count('UM?')
        self.prep.tick(self.bridge,self.now+.099)
        self.assertGreater(self.bridge.writes.count('UM?'),before)

    def test_mode_readback_mismatch_fails_even_after_positive_ack(self):
        self.configured()
        self.reply('mechanism_mode','UM,state=2')
        self.reply('mechanism_config',config(202,mode=1))
        self.assertEqual(self.prep.phase,'failed')
        self.assertNotIn('UE2',self.bridge.writes)

    def test_bad_prior_ack_can_retry_same_mode_write_without_busy_deadlock(self):
        self.stopped(mode_state=3,busy=1)
        self.reply('mechanism_diagnostics',diagnostics(102))
        self.reply('mechanism_config',config(202,mode=0))
        self.reply('mechanism_status',status(busy=1))
        self.reply('mechanism_diagnostics',diagnostics(104))
        self.reply('mechanism_config',config(203,mode=0))
        self.reply('mechanism_status',status(busy=1))
        self.assertEqual(self.prep.phase,'mode_ack')
        self.assertIn('UO2',self.bridge.writes)
        self.reply('mechanism_mode','UM,state=2')
        self.reply('mechanism_config',config(204,mode=0))
        self.finish()
        self.assertEqual(self.prep.phase,'done')

    def test_each_wait_stage_expires_and_cancelled_late_replies_do_nothing(self):
        for phase in ('stop','zero','config','mode_ack','readback','firmware','enable'):
            with self.subTest(phase=phase):
                self.setUp()
                if phase=='stop':self.prep.start(self.bridge,self.now)
                else:
                    self.stopped()
                    if phase!='zero':self.zero()
                    if phase in ('mode_ack','readback','firmware','enable'):
                        self.reply('mechanism_config',config())
                        self.reply('mechanism_status',status())
                    if phase in ('readback','firmware','enable'):
                        self.reply('mechanism_mode','UM,state=2')
                    if phase in ('firmware','enable'):
                        self.reply('mechanism_config',config(202,mode=0))
                    if phase=='enable':
                        self.reply('mechanism_info','UI,axis=2,opcode=26,valid=1,size=2,at=301,hex=006B000000')
                        self.reply('mechanism_status',status())
                self.assertEqual(self.prep.phase,phase)
                self.prep.tick(self.bridge,self.now+2.1)
                self.assertEqual(self.prep.phase,'failed')
                before=list(self.bridge.writes)
                self.now+=2.2
                self.reply('mechanism_status',status(ready='04'))
                self.assertEqual(self.bridge.writes,before)

    def test_config_readback_device_timestamp_must_advance(self):
        self.configured()
        self.reply('mechanism_mode','UM,state=2')
        self.reply('mechanism_config',config(201,mode=0))
        self.assertEqual(self.prep.phase,'readback')
        self.assertNotIn('UI1A2',self.bridge.writes)

    def test_no_progress_from_nonzero_or_invalid_speed_or_yaw_feedback(self):
        for change in ({'s1':1},{'sv':'01'},{'ys':0},{'yv':0},{'stop':'02'},
                       {'pv':'01'},{'pt1':100},{'yrx':100}):
            with self.subTest(change=change):
                self.setUp();self.stopped()
                self.reply('mechanism_diagnostics',diagnostics(102,**change))
                self.assertEqual(self.prep.phase,'zero')
                self.assertNotIn('UC2',self.bridge.writes)

    def test_old_status_cannot_supply_idle_proof_for_zero_stage(self):
        self.stopped()
        self.reply('mechanism_diagnostics',diagnostics(102))
        self.assertEqual(self.prep.phase,'zero')
        self.assertNotIn('UC2',self.bridge.writes)

    def test_cancel_after_enable_never_reports_ready_from_late_reply(self):
        self.configured(mode=0)
        self.reply('mechanism_info','UI,axis=2,opcode=26,valid=1,size=2,at=301,hex=006B000000')
        self.reply('mechanism_status',status())
        self.assertEqual(self.prep.phase,'enable')
        self.prep.cancel('已停止')
        self.reply('mechanism_status',status(ready='04'))
        self.assertEqual(self.prep.phase,'cancelled')
        self.assertEqual(self.bridge.writes.count('UE2'),1)

    def test_cold_boot_without_stop_transaction_zero_counts_can_prepare(self):
        self.prep.start(self.bridge,self.now)
        self.reply('mechanism_diagnostics',diagnostics(100,z0=0,z1=0))
        self.reply('mechanism_mode','UM,state=0')
        self.reply('mechanism_status',status())
        self.reply('mechanism_status',status())
        self.reply('mechanism_diagnostics',diagnostics(102,z0=0,z1=0))
        self.reply('mechanism_config',config(mode=0))
        self.reply('mechanism_status',status())
        self.finish()
        self.assertEqual(self.prep.phase,'done')

    def test_recovery_query_requires_a_diagnostic_received_in_recovery_phase(self):
        self.stopped(mode_state=2,busy=1)
        self.prep.tick(self.bridge,self.now+.01)
        self.assertNotIn('UC2',self.bridge.writes)
        self.reply('mechanism_diagnostics',diagnostics(102))
        self.assertIn('UC2',self.bridge.writes)

    def test_info_timestamp_and_mode_ack_cache_cannot_be_reused(self):
        self.bridge.mechanism_mode=(9,'UM,state=2')
        self.bridge.mechanism_info=(9,'UI,axis=2,opcode=26,valid=1,size=2,at=301,hex=006B000000')
        self.configured()
        self.prep.tick(self.bridge,self.now+.01)
        self.assertEqual(self.prep.phase,'mode_ack')
        self.reply('mechanism_mode','UM,state=2')
        self.reply('mechanism_config',config(202,mode=0))
        self.reply('mechanism_info','UI,axis=2,opcode=26,valid=1,size=2,at=301,hex=006B000000')
        self.assertEqual(self.prep.phase,'firmware')
        self.assertNotIn('UE2',self.bridge.writes)
        self.reply('mechanism_info','UI,axis=2,opcode=26,valid=1,size=2,at=302,hex=006B000000')
        self.reply('mechanism_status',status())
        self.assertEqual(self.prep.phase,'enable')

    def test_mode_write_requires_a_status_received_in_config_phase(self):
        self.stopped();self.zero()
        self.reply('mechanism_config',config())
        self.assertEqual(self.prep.phase,'config')
        self.assertNotIn('UO2',self.bridge.writes)
        self.reply('mechanism_status',status())
        self.assertEqual(self.prep.phase,'mode_ack')

    def test_enable_requires_a_status_received_in_firmware_phase(self):
        self.stopped();self.zero()
        self.reply('mechanism_config',config(mode=0))
        self.reply('mechanism_info','UI,axis=2,opcode=26,valid=1,size=2,at=301,hex=006B000000')
        self.assertEqual(self.prep.phase,'firmware')
        self.assertNotIn('UE2',self.bridge.writes)
        self.reply('mechanism_status',status())
        self.assertEqual(self.prep.phase,'enable')

    def test_a_nonzero_baseline_does_not_count_as_first_zero_sample(self):
        self.prep.start(self.bridge,self.now)
        self.reply('mechanism_diagnostics',diagnostics(100,s1=1))
        self.reply('mechanism_mode','UM,state=0')
        self.reply('mechanism_status',status())
        self.reply('mechanism_status',status())
        self.reply('mechanism_diagnostics',diagnostics(102))
        self.assertEqual(self.prep.phase,'zero')
        self.reply('mechanism_diagnostics',diagnostics(104))
        self.assertEqual(self.prep.phase,'config')

    def test_device_clock_regression_requires_reconnection(self):
        for kind in ('config','info','diagnostics'):
            with self.subTest(kind=kind):
                self.setUp()
                if kind=='config':self.bridge.mechanism_config=(9,config(50000))
                if kind=='info':self.bridge.mechanism_info=(9,'UI,axis=2,opcode=26,valid=1,size=2,at=50000,hex=006B000000')
                self.stopped()
                if kind=='diagnostics':
                    self.reply('mechanism_status',status())
                    self.reply('mechanism_diagnostics',diagnostics(90))
                else:
                    self.zero()
                    self.reply('mechanism_config',config(201,mode=0))
                    if kind=='info':
                        self.reply('mechanism_status',status())
                        self.reply('mechanism_info','UI,axis=2,opcode=26,valid=1,size=2,at=301,hex=006B000000')
                self.assertEqual(self.prep.phase,'failed')
                self.assertIn('主控已重启',self.prep.message)
                self.assertIn('重新连接',self.prep.message)
                self.assertNotIn('UE2',self.bridge.writes)

    def test_device_timestamp_wrap_is_forward_progress(self):
        self.bridge.mechanism_config=(9,config(0xfffffff0))
        self.configured(mode=0)
        self.finish()
        self.assertEqual(self.prep.phase,'done')

    def test_repeated_prepare_yaw_precheck_reset_requires_two_new_eligible_samples(self):
        self.prep.start(self.bridge,self.now)
        self.reply('mechanism_diagnostics',diagnostics(281000,yrx=280000))
        self.reply('mechanism_mode','UM,state=0')
        self.reply('mechanism_status',status())
        self.assertEqual(self.prep.phase,'zero')
        self.reply('mechanism_status',status())
        # UQ0 deliberately clears the yaw receive marker while verifying disable.
        self.reply('mechanism_diagnostics',diagnostics(282000,yrx=0,yv=0,ys=1))
        self.assertEqual(self.prep.phase,'zero')
        self.assertTrue(self.prep.active)
        self.assertIsNone(self.prep.zero_before)
        self.reply('mechanism_diagnostics',diagnostics(282400,yrx=282400))
        self.assertEqual(self.prep.phase,'zero')
        self.assertNotIn('UC2',self.bridge.writes)
        self.reply('mechanism_diagnostics',diagnostics(282600,yrx=282600))
        self.assertEqual(self.prep.phase,'config')
        self.reply('mechanism_config',config(282700,mode=0))
        self.reply('mechanism_status',status())
        self.reply('mechanism_info','UI,axis=2,opcode=26,valid=1,size=2,at=282800,hex=006B000000')
        self.reply('mechanism_status',status())
        self.reply('mechanism_status',status(ready='04'))
        self.assertEqual(self.prep.phase,'done')

    def test_every_ineligible_yaw_sample_clears_zero_baseline_before_timestamp_checks(self):
        for change in ({'ys':1},{'yv':0},{'yvel':50},{'yvel':-50}):
            with self.subTest(change=change):
                self.setUp();self.stopped()
                self.reply('mechanism_status',status())
                self.reply('mechanism_diagnostics',diagnostics(102,yrx=0,**change))
                self.assertEqual(self.prep.phase,'zero')
                self.assertTrue(self.prep.active)
                self.assertIsNone(self.prep.zero_before)


class BridgeCacheTests(unittest.TestCase):
    def test_typed_cache_preserves_existing_command_reply_queue(self):
        import x42s
        b=x42s.SlcanBridge.__new__(x42s.SlcanBridge)
        b._replies=[];b._reply_cv=threading.Condition();b._recorder=None
        for prefix,name in (('UT','mechanism_diagnostics'),('UC','mechanism_config'),
                            ('UI','mechanism_info'),('UM','mechanism_mode'),('UF','mechanism_fault'),
                            ('UNR','mechanism_readback')):
            line=f'{prefix},state=2'
            with patch('x42s.time.monotonic',return_value=12.5):b._handle_line(line)
            self.assertEqual(getattr(b,name,None),(12.5,line))
            self.assertIn(line,b._replies)

    def test_rejected_status_remains_visible_after_later_success(self):
        import x42s
        b=x42s.SlcanBridge.__new__(x42s.SlcanBridge)
        b._recorder=None
        with patch('x42s.time.monotonic',return_value=12.5):b._handle_line(status(ok=0))
        with patch('x42s.time.monotonic',return_value=12.6):b._handle_line(status())
        self.assertEqual(b.mechanism_rejection,(12.5,status(ok=0)))


class PanelPreparationTests(unittest.TestCase):
    def setUp(self):
        from mechanism_panel import MechanismPanel
        class Root:
            def after(self,*args):pass
        class App:
            root=Root()
            armed=False
            def __init__(self):self.bridge=Bridge();self.logs=[]
            def log(self,text):self.logs.append(text)
            def emergency_stop(self,*args,chassis_only=False):
                if not chassis_only:self.mechanisms.stop()
        self.app=App();self.p=MechanismPanel(self.app);self.app.mechanisms=self.p
        self.p.bridge=self.app.bridge
        self.p.client.receive(status(ready='01'),10.)

    def start(self):
        with patch('mechanism_panel.time.monotonic',return_value=10):self.p.enable_axis(2)
        self.assertTrue(getattr(self.p,'preparation',None), 'panel preparation integration missing')
        self.assertTrue(self.p.preparation.active)

    def test_explicit_start_blocks_other_enable_mouse_and_keyboard(self):
        self.start();before=list(self.app.bridge.writes)
        self.p.enable_axis(1)
        class Button:
            def instate(self,*args):return False
        self.p.press(0,1,Button())
        self.p.keyboard_eligible=lambda:True
        self.p.key_down=lambda vk:self.fail('keyboard must not be polled while preparing')
        self.p.check_keyboard(10.1)
        self.assertEqual(self.app.bridge.writes,before)
        self.assertTrue(self.p.busy())

    def test_stop_and_reconnect_cancel_before_enable(self):
        self.start();self.p.stop()
        self.assertFalse(self.p.preparation.active)
        self.assertEqual(self.app.bridge.writes[-1],'US')
        self.start();old=self.p.preparation
        self.app.bridge=Bridge()
        with patch('mechanism_panel.time.monotonic',return_value=10.1):self.p.tick()
        self.assertFalse(old.active)
        self.assertNotIn('UE2',self.app.bridge.writes)

    def test_id5_stays_direct_and_no_auto_preparation(self):
        with patch('mechanism_panel.time.monotonic',return_value=10):self.p.tick()
        self.assertNotIn('UQ0',self.app.bridge.writes)
        with patch('mechanism_panel.time.monotonic',return_value=10.02):self.p.enable_axis(1)
        self.assertEqual(self.app.bridge.writes[-2:],['UE1','U?'])

    def test_focus_loss_and_close_cancel_preparation(self):
        class Window:
            destroyed=False
            def winfo_exists(self):return True
            def focus_displayof(self):return None
            def destroy(self):self.destroyed=True
        self.start();self.p.window=Window();self.p.check_focus()
        self.assertFalse(self.p.preparation.active)
        self.start();window=self.p.window;self.p.close()
        self.assertTrue(window.destroyed)
        self.assertFalse(self.p.preparation.active)


if __name__=='__main__':unittest.main()
