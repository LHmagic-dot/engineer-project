"""Deterministic vector leases and physical key state; never accesses a serial port."""
import importlib.util
import unittest
from mechanism_client import parse_status


def status(token=0, va=0, seq=0, **changes):
    fields=dict(ok=1, ready='07', armed=0, fault=0, axis=255,
                token=f'{token:08X}', seq='0000', neg='00', pos='00', busy=va,
                hold='07', vec='07', va=va, vs=f'{seq:04X}', vm='00')
    fields.update(changes)
    return 'U,'+','.join(f'{k}={v}' for k,v in fields.items())


class ParseVectorTest(unittest.TestCase):
    def test_vector_fields_and_legacy_defaults(self):
        parsed=parse_status(status(3,1,12,vm='05'))
        self.assertEqual(tuple(parsed.get(k) for k in ('vec','va','vs','vm')), (7,1,12,5))
        legacy=status().split(',vec=')[0]
        self.assertEqual(parse_status(legacy).get('vec'),0)

    def test_reject_invalid_vector_fields(self):
        for changes in (dict(vec='08'),dict(va=2),dict(vs='10000'),dict(vm='08')):
            self.assertIsNone(parse_status(status(**changes)))


class ParallelTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec('parallel_client'), 'parallel client missing')
        from parallel_client import ParallelClient
        self.sent=[]
        self.starts=[]
        self.c=ParallelClient(self.sent.append,lambda:self.starts.append('chassis stopped'))
        self.c.receive(status(),0)

    def sample(self,keys=(),shift=False,now=0,eligible=True):
        self.c.sample(set(keys),shift,now,eligible)

    def arm(self,keys=(0,),shift=False):
        self.sample()
        self.sample(keys,shift,.01)
        self.assertEqual(self.sent[-1],'UB\r')
        self.assertEqual(self.starts,['chassis stopped'])
        self.c.receive(status(1,1),.02)
        self.c.tick(.03)

    def ack(self,now,**changes):
        self.c.receive(status(1,1,self.c.sequence,**changes),now)

    def test_entry_held_keys_must_release_before_start(self):
        self.sample((0,),now=.01)
        self.assertEqual(self.sent,[])
        self.sample(now=.02);self.sample((0,),now=.03)
        self.assertEqual(self.sent,['UB\r'])

    def test_three_axes_and_independent_release(self):
        self.arm((0,1,2))
        self.assertEqual(self.sent[-1],'UV000000010001+00FA+00FA+00FA\r')
        self.ack(.04)
        self.sample((0,2),now=.05);self.c.tick(.08)
        self.assertEqual(self.sent[-1],'UV000000010002+00FA+0000+00FA\r')
        self.ack(.09);self.sample(now=.1);self.c.tick(.13)
        self.assertEqual(self.sent[-1],'UV000000010003+0000+0000+0000\r')
        self.assertTrue(self.c.busy())
        self.ack(.14);self.sample((1,),True,.15);self.c.tick(.18)
        self.assertEqual(self.sent[-1],'UV000000010004+0000-00FA+0000\r')

    def test_all_seven_nonempty_key_combinations(self):
        for mask in range(1,8):
            with self.subTest(mask=mask):
                self.setUp();self.arm(tuple(a for a in range(3) if mask & (1 << a)))
                expected=''.join('+00FA' if mask & (1 << a) else '+0000' for a in range(3))
                self.assertEqual(self.sent[-1],f'UV000000010001{expected}\r')
                self.assertEqual(len(self.sent[-1].rstrip('\r')),29)

    def test_shift_is_latched_for_each_new_key(self):
        self.arm((0,))
        self.ack(.04);self.sample((0,1),True,.05);self.c.tick(.08)
        self.assertTrue(self.sent[-1].endswith('+00FA-00FA+0000\r'))
        self.ack(.09);self.sample((0,1,2),False,.1);self.c.tick(.13)
        self.assertTrue(self.sent[-1].endswith('+00FA-00FA+00FA\r'))

    def test_one_unacknowledged_frame_and_late_sequence(self):
        self.arm();before=len(self.sent)
        self.sample((0,1),now=.04);self.c.tick(.08)
        self.assertEqual(len(self.sent),before)
        self.c.receive(status(1,1,0),.09);self.c.tick(.1)
        self.assertEqual(len(self.sent),before)
        self.ack(.11);self.c.tick(.12)
        self.assertEqual(len(self.sent),before+1)

    def test_no_frame_before_new_token_confirmation(self):
        self.sample();self.sample((0,),now=.01)
        self.c.receive(status(0,1),.02);self.c.tick(.05)
        self.assertFalse(any(x.startswith('UV') for x in self.sent))

    def test_arm_timeout_and_late_arm_ack_cannot_restart(self):
        self.sample();self.sample((0,),now=.01)
        for t in (.1,.2,.31):self.c.tick(t)
        self.assertEqual(self.sent[-1],'US\r')
        self.c.receive(status(1,1),.32);self.sample((0,),now=.33);self.c.tick(.34)
        self.assertFalse(any(x.startswith('UV') for x in self.sent))

    def test_late_ack_before_next_tick_cannot_extend_deadline(self):
        self.arm();self.c.tick(.1)
        self.ack(.151)
        self.c.tick(.152)
        self.assertEqual(self.sent[-1],'US\r')
        self.assertFalse(self.c.busy())

    def test_late_arm_ack_before_next_tick_cannot_bypass_deadline(self):
        self.sample();self.sample((0,),now=.01)
        for t in (.1,.2,.29):self.c.tick(t)
        self.c.receive(status(1,1),.311);self.c.tick(.312)
        self.assertEqual(self.sent[-1],'US\r')
        self.assertFalse(any(x.startswith('UV') for x in self.sent))

    def test_focus_loss_requires_all_keys_up(self):
        self.arm();self.sample((0,),now=.04,eligible=False)
        self.assertEqual(self.sent[-1],'US\r')
        self.c.receive(status(1),.05)
        self.sample((0,),now=.06);self.sample((0,1),now=.07)
        self.assertEqual(sum(x=='UB\r' for x in self.sent),1)
        self.sample(now=.08);self.sample((1,),now=.09)
        self.assertEqual(sum(x=='UB\r' for x in self.sent),2)

    def test_ack_timeout_ui_gap_and_status_timeout_clear_intents(self):
        for scenario in ('ack','ui','status'):
            with self.subTest(scenario=scenario):
                self.setUp();self.arm()
                if scenario=='ack':
                    self.c.tick(.1);self.c.tick(.151)
                elif scenario=='ui':self.c.tick(.151)
                else:
                    # Inject an expired cached bridge snapshot independently of
                    # the shorter ACK deadline, which normally fails first.
                    self.c.status_at=-1
                    self.c.tick(.04)
                self.assertEqual(self.sent[-1],'US\r')
                self.assertFalse(self.c.busy())
                self.assertEqual(self.c.values,[0,0,0])

    def test_unsupported_firmware_never_falls_back_to_single_axis(self):
        self.c.receive(status(vec='00'),0)
        self.sample();self.sample((0,1),now=.01);self.c.tick(.02)
        self.assertEqual(self.sent,[])

    def test_reversing_axis_wait_can_keep_other_axes_running(self):
        self.arm((0,1));self.ack(.04)
        self.sample((1,),now=.05);self.c.tick(.08);self.ack(.09,vm='03')
        self.sample((0,1),True,.1);self.c.tick(.13)
        self.c.receive(status(1,1,self.c.sequence,ready='06',vm='03'),.14)
        self.c.tick(.18)
        self.assertTrue(self.c.busy())
        self.assertTrue(self.sent[-1].endswith('-00FA+00FA+0000\r'))
        self.c.receive(status(1,1,self.c.sequence,ready='06',vm='03',fault=1),.19)
        self.assertEqual(self.sent[-1],'US\r')

    def test_vm_cannot_substitute_readiness_before_session(self):
        self.c.receive(status(ready='06',vm='01'),0)
        self.sample();self.sample((0,),now=.01)
        self.assertNotIn('UB\r',self.sent)

    def test_fault_token_change_limit_and_capability_loss_stop(self):
        for changes in (dict(fault=1),dict(token=2),dict(neg='01'),dict(vec='03'),dict(va=0)):
            with self.subTest(changes=changes):
                self.setUp();self.arm((0,),True)
                self.c.receive(status(**dict(dict(token=1,va=1),**changes)),.04)
                self.assertEqual(self.sent[-1],'US\r')
                self.assertFalse(self.c.busy())

    def test_release_during_handshake_cancels(self):
        self.sample();self.sample((0,),now=.01);self.sample(now=.02)
        self.assertEqual(self.sent[-1],'US\r')
        self.c.receive(status(1,1),.03);self.c.tick(.04)
        self.assertFalse(any(x.startswith('UV') for x in self.sent))

    def test_invalid_effort_rejected(self):
        from parallel_client import ParallelClient
        for effort in (0,251,True,1.5):
            with self.assertRaises(ValueError):ParallelClient(self.sent.append,lambda:None,effort)


class PanelKeyboardTest(unittest.TestCase):
    def setUp(self):
        from mechanism_panel import MechanismPanel
        class Root:
            def after(self,*args):pass
        class Bridge:
            alive=True
            def __init__(self):self.writes=[];self.mechanism_status=(0,status())
            def _write(self,text):self.writes.append(text)
        class App:
            root=Root()
            armed=False
            def __init__(self):self.bridge=Bridge();self.events=[]
            def emergency_stop(self,*args):self.events.append('stop');self.mechanisms.stop()
            def log(self,text):self.events.append(text)
        self.app=App();self.p=MechanismPanel(self.app);self.app.mechanisms=self.p
        self.down=set();self.reads=[]
        def read(vk):self.reads.append(vk);return vk in self.down
        self.p.key_down=read
        self.p.keyboard_eligible=lambda:True
        self.assertTrue(hasattr(self.p,'parallel'), 'parallel panel integration missing')
        self.p.parallel.receive(status(),0)

    def test_keyboard_start_orders_chassis_stop_before_ub(self):
        self.p.check_keyboard(0)
        self.down={ord('J'),ord('K'),ord('L')};self.p.check_keyboard(.01)
        self.assertEqual(self.app.events,['stop'])
        self.assertEqual(self.app.bridge.writes,['US\r','UB\r'])
        self.assertTrue(self.p.busy())

    def test_no_key_poll_while_ineligible_and_recovery_does_not_autostart(self):
        self.p.keyboard_eligible=lambda:False
        self.p.check_keyboard(0);self.assertEqual(self.reads,[])
        self.p.keyboard_eligible=lambda:True
        self.down={ord('J')};self.p.check_keyboard(.01)
        self.assertEqual(self.app.bridge.writes,[])
        self.down=set();self.p.check_keyboard(.02)
        self.down={ord('J')};self.p.check_keyboard(.03)
        self.assertEqual(self.app.bridge.writes[-1],'UB\r')

    def test_reconnect_and_write_exception_require_release(self):
        from unittest.mock import patch
        self.p.tick()  # instantiate generation tied to current bridge
        with patch('mechanism_panel.time.monotonic',return_value=.01):
            self.p.parallel.receive(status(),0)
            self.p.check_keyboard(0)
            self.down={ord('J')};self.p.check_keyboard(.01)
        self.app.bridge=type(self.app.bridge)()
        with patch('mechanism_panel.time.monotonic',return_value=.02):self.p.tick()
        self.assertNotIn('UB\r',self.app.bridge.writes)
        self.down=set();self.p.check_keyboard(.03)
        def fail(text):raise OSError('offline simulated write failure')
        self.app.bridge._write=fail
        self.down={ord('K')}
        with patch('mechanism_panel.time.monotonic',return_value=.04):self.p.tick()
        self.assertFalse(self.p.parallel.busy())
        self.assertTrue(self.p.parallel.blocked)

    def test_text_focus_and_foreground_are_required(self):
        from mechanism_panel import MechanismPanel
        class Widget:
            kind='TButton'
            def winfo_class(self):return self.kind
            def winfo_toplevel(self):return window
        class Window:
            def winfo_exists(self):return True
            def focus_displayof(self):return focused
        window=Window();focused=Widget();self.p.window=window
        self.p.foreground=lambda w:True
        self.assertTrue(MechanismPanel.keyboard_eligible(self.p))
        for kind in ('Entry','TEntry','Text','TCombobox','Spinbox','TSpinbox'):
            focused.kind=kind;self.assertFalse(MechanismPanel.keyboard_eligible(self.p))
        focused.kind='TButton';self.p.foreground=lambda w:False
        self.assertFalse(MechanismPanel.keyboard_eligible(self.p))

    def test_space_escape_clear_session_and_mouse_intent_blocks_keyboard(self):
        for stop_key in (32,27):
            self.setUp();self.p.check_keyboard(0)
            self.down={ord('J')};self.p.check_keyboard(.01)
            self.down.add(stop_key);self.p.check_keyboard(.02)
            self.assertEqual(self.app.bridge.writes[-1],'US\r')
            self.assertFalse(self.p.parallel.busy())
            self.assertTrue(self.p.parallel.blocked)
        self.setUp();self.p.client.intent=(0,250)
        self.p.check_keyboard(0)
        self.assertEqual(self.reads,[])


if __name__=='__main__':unittest.main()
