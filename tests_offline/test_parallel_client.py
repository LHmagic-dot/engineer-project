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

    def test_linked_partial_releases_with_delayed_compact_acks(self):
        # Deterministic jitter in PC sampling, compact replies and full status.
        # Use the production panel profile and an independent direction latch.
        import random
        from mechanism_panel import keyboard_client
        rng=random.Random(26)
        tx=[]
        c=keyboard_client(tx.append,lambda:"drive")
        flags=dict(mix=1,uack=1,jh=1,ymax=5000)
        c.receive(status(**flags),0)
        c.sample(set(),False,0)
        c.sample({0,1,2},False,.01)
        self.assertEqual(tx.pop(),"UBH\r")
        tok=0x80ff0012
        c.receive(status(tok,1,vd=1,**flags),.02)
        c.tick(.02);tx.clear()
        expected=[3500,150,150]
        keys={0,1,2}
        at=last_full=last_vector=.02
        due=.05
        count=changes=0
        for step in range(10000):
            at+=rng.uniform(.014,.034)
            if due is not None and due<=at:
                c.receive(f"UK,V,{tok:08X},{c.sequence:04X}",due)
                due=None
            if at-last_full>.18:
                seq=c.sequence if due is None else (c.sequence-1)&65535
                c.receive(status(tok,1,seq,vm="07",vd=1,**flags),at)
                last_full=at
            if step%4==0:
                mask=rng.randint(1,7)
                fresh={i for i in range(3) if mask&(1<<i)}
                reverse=bool(rng.randrange(2))
                for i,magnitude in enumerate((3500,150,150)):
                    if i not in fresh:expected[i]=0
                    elif i not in keys:expected[i]=-magnitude if reverse else magnitude
                changes+=int(fresh!=keys)
                keys=fresh
            c.sample(keys,reverse,at)
            c.tick(at)
            self.assertEqual(c.phase,"active")
            self.assertLess(at-last_vector,.12)
            if tx:
                self.assertIsNone(due)
                packet=tx.pop()
                self.assertFalse(tx)
                self.assertEqual(packet,f"UV{tok:08X}{c.sequence:04X}"+
                                 "".join(f"{v:+05X}" for v in expected)+"\r")
                last_vector=at;count+=1
                due=at+rng.uniform(.003,.048)
        self.assertGreater(count,3800)
        self.assertGreater(changes,2000)
        c.tick(at+.151)
        self.assertEqual(tx,["US\r"])
        self.assertFalse(c.busy())
        c.sample(keys,False,at+.16)
        self.assertEqual(len(tx),1)

    def test_partial_release_preempts_periodic_renewal_but_never_outstanding_ack(self):
        self.arm((0,1,2))
        self.sample((0,2),now=.035)
        self.c.tick(.035)
        self.assertEqual(len(self.sent),2)
        self.ack(.037)
        self.c.tick(.038)
        self.assertTrue(self.sent[-1].endswith('+00FA+0000+00FA\r'),self.sent)
        self.ack(.039)
        self.c.tick(.04)
        self.assertEqual(len(self.sent),3)
        self.sample(now=.041)
        self.c.tick(.042)
        self.assertTrue(self.sent[-1].endswith('+0000+0000+0000\r'))
        self.c.tick(.1621)
        self.assertEqual(self.sent[-1],'US\r')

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

    def test_per_axis_profile_latches_direction_and_releases_independently(self):
        from parallel_client import ParallelClient
        self.c=ParallelClient(self.sent.append,lambda:self.starts.append('chassis stopped'),axis_efforts=(250,150,150))
        self.c.receive(status(),0)
        self.arm((0,1,2))
        self.assertEqual(self.sent[-1],'UV000000010001+00FA+0096+0096\r')
        self.ack(.04)
        self.sample((0,1),now=.05);self.c.tick(.08)
        self.assertEqual(self.sent[-1],'UV000000010002+00FA+0096+0000\r')
        self.ack(.09)
        self.sample((0,1,2),True,.1);self.c.tick(.13)
        self.assertEqual(self.sent[-1],'UV000000010003+00FA+0096-0096\r')
        self.ack(.14);self.sample((0,1,2),False,.15);self.c.tick(.18)
        self.assertTrue(self.sent[-1].endswith('+00FA+0096-0096\r'))

    def test_yaw_high_profile_keeps_stepper_limits(self):
        from parallel_client import ParallelClient
        self.c=ParallelClient(self.sent.append,lambda:self.starts.append('chassis stopped'),axis_efforts=(1000,150,150))
        self.c.receive(status(),0);self.arm((0,1,2))
        self.assertEqual(self.sent[-1],'UV000000010001+03E8+0096+0096\r')

    def test_invalid_per_axis_profile_rejected(self):
        from parallel_client import ParallelClient
        for profile in ((),(1,2),(1,2,3,4),(0,150,150),(5001,150,150),(1000,251,150),(1000,150,251),(True,150,150),(250,1.5,150)):
            with self.subTest(profile=profile), self.assertRaises(ValueError):
                ParallelClient(self.sent.append,lambda:None,axis_efforts=profile)

    def test_default_clients_refuse_probe_firmware(self):
        self.c.receive(status(yprobe=100),0)
        self.sample();self.sample((0,),now=.01)
        self.assertEqual(self.sent,[])
        self.assertFalse(self.c.busy())
        from mechanism_client import ManualClient
        ordinary=ManualClient(self.sent.append)
        ordinary.receive(status(yprobe=100),0)
        self.assertFalse(ordinary.press(0,1,.01))
        diagnostic=ManualClient(self.sent.append,allow_probe=True)
        diagnostic.receive(status(yprobe=100),0)
        self.assertTrue(diagnostic.press(0,1,.01,effort=1))

    def test_explicit_diagnostic_parallel_client_can_start_probe(self):
        from parallel_client import ParallelClient
        c=ParallelClient(self.sent.append,lambda:None,axis_efforts=(1000,150,150),allow_probe=True)
        c.receive(status(yprobe=200),0)
        c.sample(set(),False,0);c.sample({0},False,.01)
        self.assertEqual(self.sent,['UB\r'])
        c.receive(status(1,1,yprobe=200),.02);c.tick(.03)
        self.assertEqual(self.sent[-1],'UV000000010001+03E8+0000+0000\r')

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

    def test_pre_arm_requires_all_three_axes_ready_even_for_one_key(self):
        for ready in ('01','03','05','06'):
            with self.subTest(ready=ready):
                self.setUp();self.c.receive(status(ready=ready),0)
                self.sample();self.sample((0,),now=.01)
                self.assertNotIn('UB\r',self.sent)
                self.assertEqual(self.starts,[])
                self.assertFalse(self.c.busy())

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

    def test_panel_explains_held_key_without_auto_start_after_busy(self):
        self.p.parallel.receive(status(busy=1),.01)
        self.p.check_keyboard(.02)
        self.down={ord("K")}
        self.p.check_keyboard(.04)
        self.assertTrue(self.p.release_required)
        self.p.parallel.receive(status(),.05)
        self.p.check_keyboard(.06)
        self.assertTrue(self.p.release_required)
        self.assertFalse(self.p.parallel.busy())
        self.down.clear();self.p.check_keyboard(.07)
        self.assertFalse(self.p.release_required)
        self.down={ord("K")};self.p.check_keyboard(.08)
        self.assertTrue(self.p.parallel.busy())
        self.assertFalse(any("UR" in x for x in self.app.bridge.writes))

    def test_panel_routes_compact_ack_before_next_tick(self):
        from unittest.mock import patch
        self.p.bridge=self.app.bridge;self.p.last_status=self.app.bridge.mechanism_status
        self.p.parallel.receive(status(uack=1),0);self.p.parallel.sample(set(),False,0);self.p.parallel.sample({0},False,.01)
        self.p.parallel.receive(status(token=1,va=1,uack=1),.02);self.p.parallel.tick(.03)
        self.assertTrue(self.p.parallel.in_flight)
        self.app.bridge.mechanism_ack=(.04,'UK,V,00000001,0001')
        self.p.check_hold=lambda:None;self.p.check_keyboard=lambda now:None
        with patch('mechanism_panel.time.monotonic',return_value=.04):self.p.tick()
        self.assertFalse(self.p.parallel.in_flight)

    def test_mouse_uses_same_axis_speed_profile(self):
        from unittest.mock import patch
        class Button:
            def instate(self,states):return False
        self.p.client.receive(status(),0)
        with patch('mechanism_panel.time.monotonic',return_value=.01):
            self.p.press(0,1,Button())
        self.assertEqual(self.p.mouse_intent,(0,1000))
        self.assertIsNone(self.p.client.intent)
        self.assertEqual(self.p.parallel.values,[1000,0,0])
        self.assertEqual(self.app.bridge.writes[-1],'UB\r')
        self.p.parallel.receive(status(1,1),.02)
        with patch('mechanism_panel.time.monotonic',return_value=.03):self.p.release()
        self.assertEqual(self.p.parallel.values,[0,0,0])
        self.assertTrue(self.p.parallel.busy())
        self.assertTrue(self.p.mouse_session)

    def test_mouse_blocks_axis_keys_but_space_still_stops(self):
        self.p.mouse_session=True;self.p.mouse_intent=(0,1000)
        self.p.parallel.phase='active';self.p.parallel.values=[1000,0,0]
        self.down={ord('K')};self.p.check_keyboard(.02)
        self.assertEqual(self.p.parallel.values,[1000,0,0])
        self.down.add(32);self.p.check_keyboard(.03)
        self.assertFalse(self.p.mouse_session)
        self.assertIsNone(self.p.mouse_intent)
        self.assertFalse(self.p.parallel.busy())

    def test_mouse_precheck_release_cancels_and_requires_new_press(self):
        from unittest.mock import patch
        class Button:
            def instate(self,states):return False
        with patch('mechanism_panel.time.monotonic',return_value=.01):self.p.press(0,1,Button())
        self.assertTrue(self.p.mouse_session)
        with patch('mechanism_panel.time.monotonic',return_value=.03):self.p.release()
        self.assertFalse(self.p.parallel.busy())
        self.assertEqual(self.app.bridge.writes[-1],'US\r')
        self.p.parallel.receive(status(1,1),.04)
        self.assertFalse(self.p.parallel.busy())

    def test_mouse_refuses_partial_preparation_and_explains_required_axes(self):
        from unittest.mock import patch
        class Button:
            def instate(self,states):return False
        for ready in ('01','03','05','06'):
            with self.subTest(ready=ready):
                self.setUp()
                self.p.client.receive(status(ready=ready),0)
                self.p.parallel.receive(status(ready=ready),0)
                with patch('mechanism_panel.time.monotonic',return_value=.01):
                    self.p.press(0,1,Button())
                self.assertNotIn('UB\r',self.app.bridge.writes)
                self.assertFalse(self.p.mouse_session)
                self.assertTrue(any('ID5' in event and 'ID6' in event for event in self.app.events))

    def mouse_tail(self):
        from unittest.mock import patch
        class Button:
            def instate(self,states):return False
        class Window:
            focused=True
            def winfo_exists(self):return True
            def focus_displayof(self):return self if self.focused else None
            def winfo_toplevel(self):return self
        self.p.window=Window();self.p.foreground=lambda w:True
        self.p.client.receive(status(),0)
        with patch('mechanism_panel.time.monotonic',return_value=.01):
            self.p.press(0,1,Button())
        self.p.parallel.receive(status(1,1,vm='01',busy=1),.02)
        self.p.parallel.tick(.03)
        self.p.parallel.receive(status(1,1,seq=1,vm='01',busy=1),.04)
        with patch('mechanism_panel.time.monotonic',return_value=.05):self.p.release()
        self.assertTrue(self.p.mouse_session)
        self.assertIsNone(self.p.mouse_intent)

    def test_mouse_tail_stops_on_focus_or_foreground_loss_without_focusout_event(self):
        for loss in ('focus','foreground','window'):
            with self.subTest(loss=loss):
                self.setUp();self.mouse_tail()
                if loss=='focus':self.p.window.focused=False
                elif loss=='foreground':self.p.foreground=lambda w:False
                else:self.p.window=None
                self.p.check_hold()
                self.assertFalse(self.p.mouse_session)
                self.assertFalse(self.p.parallel.busy())
                self.assertEqual(self.app.bridge.writes[-1],'US\r')

    def test_lost_mouse_release_event_stops_held_smooth_session(self):
        self.mouse_tail()
        self.p.mouse_intent=(0,1000);self.p.held_button=object()
        self.p.mouse_down=lambda:False
        self.p.check_hold()
        self.assertFalse(self.p.mouse_session)
        self.assertFalse(self.p.parallel.busy())
        self.assertEqual(self.app.bridge.writes[-1],'US\r')

    def test_mouse_tail_keeps_smoothing_without_polling_released_mouse_button(self):
        self.mouse_tail()
        before=len(self.app.bridge.writes)
        self.p.mouse_down=lambda:self.fail('tail must not require the released button')
        self.p.check_hold()
        self.assertTrue(self.p.mouse_session)
        self.assertTrue(self.p.parallel.busy())
        self.assertEqual(len(self.app.bridge.writes),before)

    def test_fault_requests_reason_once_and_logs_reply(self):
        from unittest.mock import patch
        self.app.bridge.mechanism_status=(1,status(fault=1))
        with patch('mechanism_panel.time.monotonic',return_value=1):self.p.tick()
        self.assertIn('UF?\r',self.app.bridge.writes)
        self.app.bridge.mechanism_fault=(1.01,'UF,source=PV,reason=LEASE_EXPIRED,axis=255,at=123')
        with patch('mechanism_panel.time.monotonic',return_value=1.02):self.p.tick()
        self.assertEqual(self.app.bridge.writes.count('UF?\r'),1)
        self.assertTrue(any('LEASE_EXPIRED' in text for text in self.app.events))

    def test_release_hold_button_requires_idle_axes_and_confirmed_zero(self):
        from unittest.mock import patch
        c=self.p.parallel
        c.receive(status(mix=1,uack=1,jh=1),0)
        c.sample(set(),False,0);c.sample({0},False,.01)
        c.receive(status(1,1,mix=1,vd=1,uack=1,jh=1),.02);c.tick(.03)
        c.sample(set(),False,.04)
        c.receive(status(1,1,1,mix=1,vd=1,uack=1,jh=2),.05);c.tick(.08)
        self.assertFalse(self.p.can_release_hold(.09))
        c.receive(status(1,1,2,mix=1,vd=1,uack=1,jh=2,vm='02'),.09)
        self.assertFalse(self.p.can_release_hold(.10))
        c.receive(status(1,1,2,mix=1,vd=1,uack=1,jh=2),.11)
        self.assertTrue(self.p.can_release_hold(.12))
        with patch('mechanism_panel.time.monotonic',return_value=.12):self.p.release_hold()
        self.assertFalse(c.busy())
        self.assertEqual(self.app.bridge.writes[-1],'US\r')
        self.assertNotIn('UX\r',self.app.bridge.writes)

    def test_keyboard_j_hold_lease(self):
        c=self.p.parallel
        c.receive(status(mix=1,uack=1,jh=1,ymax=5000),0)
        c.sample(set(),False,0)
        c.sample({0},False,.01)
        self.assertEqual(self.app.bridge.writes[-1],'UBH\r')
        def receive(seq,t):
            c.receive(status(1,1,seq,busy=1,vm='00',mix=1,vd=1,uack=1,jh=2,ymax=5000),t)
        receive(0,.02);c.tick(.03)
        c.sample(set(),False,.04)
        for i in range(1,31):
            t=.03+i*.05
            receive(i,t);c.tick(t)
            self.assertTrue(c.busy())
            self.assertTrue(self.app.bridge.writes[-1].endswith('+0000+0000+0000\r'))
        c.sample({0,1},True,1.54)
        receive(31,1.58);c.tick(1.58)
        self.assertTrue(self.app.bridge.writes[-1].endswith('-0DAC-0096+0000\r'))
        c.sample(set(),False,1.60,False)
        self.assertFalse(c.busy())
        self.assertEqual(self.app.bridge.writes[-1],'US\r')

    def test_first_wheel_fault_shows_frozen_speed_and_age(self):
        from unittest.mock import patch
        self.app.bridge.mechanism_status=(1,status(fault=1))
        with patch('mechanism_panel.time.monotonic',return_value=1):self.p.tick()
        self.app.bridge.mechanism_fault=(1.01,'UF,source=APP,reason=CHASSIS_FEEDBACK,axis=255,at=123,why=STALE,wheel=3,rpm=12,age=301')
        with patch('mechanism_panel.time.monotonic',return_value=1.02):self.p.tick()
        for value in ('ID3','12 RPM','301 ms'):self.assertIn(value,self.p.fault_text)

    def test_first_fault_archive_and_stepper_reason(self):
        from unittest.mock import patch
        archive=[]
        self.app.archive_mechanism_fault=archive.append
        self.app.bridge.mechanism_status=(1,status(fault=1))
        self.app.bridge.mechanism_diagnostics=(.99,'UT,fr=1,fa=1,fs=89,fc=15')
        with patch('mechanism_panel.time.monotonic',return_value=1):self.p.tick()
        self.app.bridge.mechanism_fault=(1.01,'UF,source=APP,reason=PORT_FAULT,axis=255,at=123')
        with patch('mechanism_panel.time.monotonic',return_value=1.02):self.p.tick()
        self.assertFalse(archive)
        self.app.bridge.mechanism_diagnostics=(1.04,'UT,pf=1,cf=0,yf=0,fr=1,fa=2,fs=-97,fc=-15')
        for now in (1.05,1.1,1.2):
            with patch('mechanism_panel.time.monotonic',return_value=now):self.p.tick()
        self.assertEqual(len(archive),1)
        self.assertIn('ID6',self.p.fault_text)
        self.assertIn('-9.7',self.p.fault_text)
        self.assertIn('PORT_FAULT',archive[0]['cause'])
        self.assertIn('fs=-97',archive[0]['diagnostics'])
        self.assertNotIn('UR',self.app.bridge.writes)

    def test_uncertain_diagnostic_not_overwritten_by_previous_connection(self):
        from unittest.mock import patch
        archive=[]
        self.app.archive_mechanism_fault=archive.append
        self.app.bridge.mechanism_status=(1,status(fault=1))
        self.app.bridge.mechanism_diagnostics=(.4,'UT,fr=1,fa=1,fs=89,fc=15')
        for now in (1.,1.1,1.9,2.0):
            with patch('mechanism_panel.time.monotonic',return_value=now):self.p.tick()
        self.assertEqual(len(archive),1)
        self.assertIsNone(archive[0]['diagnostics'])
        self.assertIsNone(archive[0]['cause'])

    def test_driver_speed_fault_shows_detail_without_hiding_primary_reason(self):
        from unittest.mock import patch
        self.app.bridge.mechanism_status=(1,status(fault=1))
        with patch('mechanism_panel.time.monotonic',return_value=1):self.p.tick()
        self.app.bridge.mechanism_fault=(1.01,'UF,source=APP,reason=PORT_FAULT,axis=255,at=123')
        self.app.bridge.mechanism_diagnostics=(1.01,'UT,pf=0,cf=0,ys=10,yf=6,yfv=-261,ypeak=261050')
        with patch('mechanism_panel.time.monotonic',return_value=1.02):self.p.tick()
        self.assertIn('0.261',self.p.fault_text)
        self.assertTrue(any('yf=6' in x for x in self.app.events))

    def test_measured_precheck_fault_names_the_actual_limit(self):
        from unittest.mock import patch
        self.app.bridge.mechanism_status=(1,status(fault=1))
        with patch('mechanism_panel.time.monotonic', return_value=1):
            self.p.tick()
        self.app.bridge.mechanism_fault=(1.01,'UF,source=APP,reason=PORT_FAULT,axis=255,at=49431')
        self.app.bridge.mechanism_diagnostics=(1.02,'UT,pf=0,cf=0,ys=10,yf=3,yreg=60,ybus=19762,yuv=15000,yraw=1100880512')
        with patch('mechanism_panel.time.monotonic', return_value=1.03):
            self.p.tick()
        self.assertIn('19.763',self.p.fault_text)
        self.assertIn('20.000',self.p.fault_text)
        self.assertIn('低于',self.p.fault_text)
        self.assertIn('供电',self.p.fault_text)
        self.assertNotIn('UR\r', self.app.bridge.writes)

    def test_supply_parameter_fault_shows_measured_voltage(self):
        from unittest.mock import patch
        self.app.bridge.mechanism_status=(1,status(fault=1))
        with patch('mechanism_panel.time.monotonic',return_value=1):self.p.tick()
        self.app.bridge.mechanism_fault=(1.01,'UF,source=APP,reason=PORT_FAULT,axis=255,at=123')
        self.app.bridge.mechanism_diagnostics=(1.01,'UT,pf=0,cf=0,ys=10,yf=3,yreg=60,ybus=15615,yuv=15000')
        with patch('mechanism_panel.time.monotonic',return_value=1.02):self.p.tick()
        self.assertIn('15.6',self.p.fault_text)
        self.assertIn('供电',self.p.fault_text)
        self.assertIn('15.0',self.p.fault_text)

    def test_primary_lease_fault_is_not_replaced_by_secondary_driver_fault(self):
        from unittest.mock import patch
        self.app.bridge.mechanism_status=(1,status(fault=1))
        with patch('mechanism_panel.time.monotonic',return_value=1):self.p.tick()
        self.app.bridge.mechanism_fault=(1.01,'UF,source=PV,reason=COMMAND_TIMEOUT,axis=255,at=123')
        self.app.bridge.mechanism_diagnostics=(1.01,'UT,pf=0,cf=0,ys=10,yf=6,yfv=-261,ypeak=261050')
        with patch('mechanism_panel.time.monotonic',return_value=1.02):self.p.tick()
        self.assertNotIn('0.261',self.p.fault_text)
        self.assertFalse(any('yf=6' in x for x in self.app.events))

    def test_missing_fault_reply_is_retried_without_reset(self):
        from unittest.mock import patch
        self.app.bridge.mechanism_status=(1,status(fault=1))
        with patch('mechanism_panel.time.monotonic',return_value=1):self.p.tick()
        with patch('mechanism_panel.time.monotonic',return_value=1.6):self.p.tick()
        self.assertEqual(self.app.bridge.writes.count('UF?\r'),2)
        self.assertFalse(any('UR' in text for text in self.app.bridge.writes))

    def test_mixed_drive_and_axes(self):
        self.app.armed=True
        self.p.parallel.receive(status(mix=1,uack=1,ymax=5000),0)
        self.p.check_keyboard(0)
        self.down={ord('J'),ord('K'),ord('L')};self.p.check_keyboard(.01)
        self.assertEqual(self.app.events,[])
        self.assertEqual(self.app.bridge.writes,['UBD\r'])
        self.p.parallel.receive(status(1,1,mix=1,vd=1,uack=1,ymax=5000),.02)
        self.p.parallel.tick(.03)
        self.assertTrue(self.app.bridge.writes[-1].endswith('+0DAC+0096+0096\r'))
        self.p.parallel.receive(status(1,1,1,mix=1,vd=1,uack=1,ymax=5000),.04)
        self.down={ord('K')};self.p.check_keyboard(.06);self.p.parallel.tick(.08)
        self.assertTrue(self.app.bridge.writes[-1].endswith('+0000+0096+0000\r'))
        self.p.parallel.receive(status(1,1,2,mix=1,vd=0,uack=1,ymax=5000),.09)
        self.assertEqual(self.app.bridge.writes[-1],'US\r')
        self.assertFalse(self.p.parallel.busy())

    def test_mixed_idle_closes_only_after_zero_and_standstill(self):
        c=self.p.parallel
        c.receive(status(mix=1,uack=1),0)
        c.sample(set(),False,0);c.sample({1},False,.01)
        c.receive(status(1,1,vd=1,mix=1,uack=1),.02);c.tick(.03)
        c.sample(set(),False,.04)
        c.receive(status(1,1,1,busy=0,vd=1,mix=1,uack=1),.05)
        self.assertTrue(c.busy())
        c.tick(.08)
        c.receive(status(1,1,2,busy=1,vm='02',vd=1,mix=1,uack=1),.09)
        self.assertTrue(c.busy())
        c.receive(status(1,1,2,busy=0,vd=1,mix=1,uack=1),.10)
        self.assertFalse(c.busy())
        self.assertEqual(self.app.bridge.writes[-1],'US\r')

    def test_single_wheel_never_mixes(self):
        self.app.test_wheel=('LF',1)
        self.p.parallel.receive(status(mix=1,uack=1),0)
        self.p.check_keyboard(0);self.down={ord('K')};self.p.check_keyboard(.01)
        self.assertEqual(self.app.bridge.writes,[])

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

    def test_explicit_emergency_disables_before_ordinary_cleanup(self):
        now=__import__('time').monotonic()
        self.p.client.status={'armed':0,'va':1,'busy':1}
        self.p.client.status_at=now
        self.p.emergency_stop()
        self.assertEqual(self.app.bridge.writes[-2:],['UX\r','US\r'])
        self.assertFalse(self.p.parallel.busy())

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
