"""Closed-loop and message-path checks with a fake clock. No hardware access."""
import binascii
import itertools
import math
from pathlib import Path
import subprocess
import threading
import unittest
from types import SimpleNamespace

import drive
import heading_assist as ha
import ops_display
import x42s
from test_keyboard_drive import (FakeClock, fake_monotonic, gui_app, make_ctrl,
                                 feed_healthy, ZERO)


def values(i, yaw, **changes):
    t = (i * 100) & 0xffffffff
    row = [t, t, i & 65535, 0, 0, yaw, ha.angle(yaw), 2000, 0, 0, 0, 0, 1, 1,
           0 if i else 2, 1, i + 1, 0, 0, 0, 0, 0]
    for k, v in changes.items():
        row[int(k)] = v
    return row


def packet(query, row):
    body = 'OP2,' + query[2:6] + ',' + ','.join(map(str, row))
    return body + f",{binascii.crc_hqx(body.encode('ascii'), 65535):04X}"


def publish(b, i, yaw=0, changes=None):
    row = values(i, yaw, **(changes or {}))
    b.ops_sample = b.ops_link.accept(packet(b.ops_link.request(), row))
    assert b.ops_sample


def bridge():
    return SimpleNamespace(alive=True, ops_v2=True, ops_link=ops_display.OpsLink())


def plan(cfg, action, speed=80):
    return drive.wheel_speeds(*drive.axes_from_actions({action}), speed, cfg)


def yaw_trim(r, base):
    return (-r['LF'] + r['RF'] - r['LR'] + r['RR']) / 4 - (
        -base['LF'] + base['RF'] - base['LR'] + base['RR']) / 4


class TestLink(unittest.TestCase):
    def test_more_frequent_ops_preserves_outstanding_token(self):
        with fake_monotonic(FakeClock()) as clock:
            b=x42s.SlcanBridge.__new__(x42s.SlcanBridge)
            b.ops_link=ops_display.OpsLink()
            b.ops_v2=True
            sent=[]
            b._write=sent.append
            b.poll_ops()
            clock.advance(.050)
            b.poll_ops()
            self.assertEqual(len(sent),1)
            clock.advance(.022)
            self.assertTrue(b.ops_link.accept(packet(sent[0], values(0,0))))
            generation=b.ops_link.read()[0]
            b.poll_ops()
            clock.advance(.081)
            b.poll_ops()
            self.assertEqual(len(sent),3)
            self.assertGreater(b.ops_link.read()[0],generation)
            self.assertIsNone(b.ops_link.read()[1])
            self.assertIsNone(b.ops_link.accept(packet(sent[1],values(1,0))))
            self.assertIsNone(b.ops_link.read()[1])

    def test_motor_loop_ops_first_and_between_polls(self):
        from unittest.mock import patch
        with fake_monotonic(FakeClock()) as clock:
            br,ctrl=make_ctrl()
            events=[]
            br.ops_v2=True
            ctrl._running=True
            def ops():
                events.append(('ops',round(clock(),3)))
            br.poll_ops=ops
            def send(addr,data):
                events.append((data[0],round(clock(),3)))
            br.send=send
            def sleep(dt):
                clock.advance(dt)
                if clock()>=1000.199:ctrl._running=False
            with patch.object(x42s.time,'sleep',sleep):
                ctrl._loop()
            self.assertEqual(events[0],('ops',1000.0))
            self.assertEqual([at for name,at in events if name=='ops'],[1000,1000.05,1000.1,1000.15])
            self.assertEqual([at for name,at in events if name==0x35],[1000]*4+[1000.1]*4)
            self.assertEqual([at for name,at in events if name==0x36],[1000]*4)

    def test_verified_cold_bias_limit(self):
        import time
        for bias, cal, learn, ok in [(62000,1,2,True),(-90000,1,0,True),(90001,1,2,False),
                                     (-91000,1,2,False),(66000,0,2,False),(60000,1,1,False)]:
            b = bridge()
            publish(b,0,changes={'7':bias,'13':cal,'14':learn})
            self.assertEqual(ha.feedback(b,time.monotonic()) is not None,ok)

    def test_real_firmware_reply(self):
        exe = Path(__file__).resolve().parents[1]/'cmake-build-debug/host_tests/ops_port.exe'
        wire = subprocess.check_output([str(exe), 'wire']).decode('ascii').rstrip('\r')
        b = x42s.SlcanBridge.__new__(x42s.SlcanBridge)
        b.errors = 0
        b._running = True
        b._reply_cv = threading.Condition()
        b._replies = []
        writes = []
        def send(cmd):
            writes.append(cmd)
            b._handle_line({'V\r':'V1013', 'L?\r':'LOPS2', 'P2BEEF\r':wire}.get(cmd, ''))
        b._write = send
        b.open_channel()
        self.assertTrue(b.ops_v2)
        b.ops_link._token = 0xbeee
        b.request_telemetry()
        self.assertEqual(writes[-1], 'P2BEEF\r')
        self.assertEqual(b.ops_sample[1][6], -178090)
        self.assertEqual(b.ops_sample[1][14], 2)
        b._handle_line('OP1,' + ','.join(map(str, values(0, 4321))))
        self.assertEqual(b.ops_sample[1][6], -178090)
        b._handle_line(wire)
        self.assertIsNone(b.ops_link.read()[1])

    def test_legacy_display_only(self):
        b = x42s.SlcanBridge.__new__(x42s.SlcanBridge)
        writes = []
        b._write, b.errors, b._running = writes.append, 0, True
        for reply in ('L LEGACY_DISABLED OPS_USE_P?', 'L DISABLED_OPS_NOT_INSTALLED', 'LNAV1'):
            b._command = lambda cmd, *a, **kw: 'V1013' if cmd == 'V' else reply
            b.open_channel()
            writes.clear()
            b.request_telemetry()
            self.assertEqual(writes, ['P?\r'] if 'P?' in reply else ['L2\rL\r'] if reply=='LNAV1' else [])
            b._handle_line('OP1,' + ','.join(map(str, values(0, 0))))
            self.assertTrue(b.ops_sample)
            self.assertIsNone(ha.feedback(b, 0))

    def test_token_crc_delay_range(self):
        with fake_monotonic(FakeClock()) as clock:
            link = ops_display.OpsLink()
            link._token = 65535
            self.assertEqual(link.request(), 'P20000\r')
            for corrupt in (lambda p:p[:-1], lambda p:p.replace('OP2','OP1'),
                            lambda p:p + '0', lambda p:p.replace(',2000,',',3000,')):
                self.assertIsNone(link.accept(corrupt(packet(link.request(), values(0, 0)))))
            row = values(0, 0)
            for bad in (row[:-1], row + [0], values(1, 0, **{'14':3}), values(1, 0, **{'6':180000})):
                self.assertIsNone(link.accept(packet(link.request(), bad)))
            p = packet(link.request(), row)
            link.request()
            self.assertIsNone(link.accept(p))
            p = packet(link.request(), row)
            clock.advance(.081)
            self.assertIsNone(link.accept(p))
            publish(b := bridge(), 0)
            b.ops_link.request()
            clock.advance(.081)
            self.assertIsNone(b.ops_link.read()[1])


class TestAssist(unittest.TestCase):
    def test_wheel_limits_directions_and_wrap(self):
        with fake_monotonic(FakeClock()) as clock:
            for action, sign, speed, trim in itertools.product(sorted(ha.TRANSLATE), (-1,1),
                                                               (5,12,20,40,80,120), (-12,0,12)):
                cfg = drive.DriveConfig(strafe_rpm=80, strafe_a_pct=trim, strafe_d_pct=trim)
                b, h, r = bridge(), ha.HeadingAssist(), plan(cfg, action, speed)
                for i in range(18):
                    clock.advance(.1)
                    publish(b, i, sign * (179900 + 260*min(i,15)))
                    out = h.apply(clock(), {action}, cfg, r, r, b, i==0)
                    self.assertFalse(h.reason)
                    self.assertLessEqual(yaw_trim(out, r)*sign, 0)
                    self.assertEqual(out, h.apply(clock(), {action}, cfg, r, r, b, False))
                    for w in drive.WHEELS:
                        self.assertGreaterEqual(r[w]*out[w], 0)
                        self.assertLessEqual(abs(out[w]), abs(r[w]))
                        self.assertLessEqual(abs(out[w]-r[w]), min(6,.15*abs(r[w])))
                    if i < 3:
                        self.assertEqual(out, r)
                if speed >= 20:
                    self.assertLess(yaw_trim(out,r)*sign, 0)

    def test_dropout_latches_until_release(self):
        with fake_monotonic(FakeClock()) as clock:
            for fault in ('crc','loss','delay','same','keys','mapping','jump','turn','link','bias',
                          'old','stop','combo','command','reverse','time','seq','segment','valid','angle'):
                cfg, b, h = drive.DriveConfig(), bridge(), ha.HeadingAssist()
                r, keys = plan(cfg,'forward'), {'forward'}
                def apply():
                    return h.apply(clock(),keys,cfg,r,r,b,False)
                for i in range(7):
                    clock.advance(.1)
                    publish(b,i,i*240)
                    h.apply(clock(),keys,cfg,r,r,b,i==0)
                self.assertNotEqual(apply(),r)
                clock.advance(.1)
                fields = {'bias':{'13':0},'old':{'0':931},'jump':{'6':5100},'angle':{'6':-6250},
                          'time':{'1':601},'seq':{'2':4},'segment':{'15':2},'valid':{'12':0},
                          'same':{'2':6,'16':7},'reverse':{'2':5}}
                if fault=='crc':
                    b.ops_link.request()
                    b.ops_link.accept('OP2,broken')
                if fault=='loss':
                    b.ops_link.request()
                publish(b,7,1520,fields.get(fault))
                if fault=='delay': clock.advance(.25)
                if fault=='link': b.alive=False
                if fault=='mapping': cfg.reverse['RR']=False
                if fault=='keys': keys={'back'}
                if fault=='combo': keys={'left','forward'}
                if fault=='turn': keys={'cw'}
                if fault=='command': r=plan(cfg,'forward',40)
                if fault=='stop': r=ZERO
                self.assertEqual(apply(), r, fault)
                self.assertTrue(h.reason, fault)
                publish(b,8,400)
                self.assertEqual(apply(), r)
                self.assertIsNotNone(h.reason)
                h.reset()
                self.assertIsNone(h.ref)

    def test_no_acquisition_in_motion_or_early(self):
        with fake_monotonic(FakeClock()) as clock:
            cfg = drive.DriveConfig()
            r = plan(cfg,'left')
            for wheel_flag, stopped in [(0,True),(1,True),(2,False)]:
                h, b = ha.HeadingAssist(), bridge()
                publish(b,0,0,{'14':wheel_flag})
                self.assertEqual(h.apply(clock(),{'left'},cfg,r,r,b,stopped),r)
                self.assertIsNone(h.ref)
                publish(b,0)
                self.assertEqual(h.apply(clock(),{'left'},cfg,r,r,b,True),r)
                self.assertIsNone(h.ref)

    def test_wrap_duplicate_polls_and_repeated_loss(self):
        with fake_monotonic(FakeClock()) as clock:
            cfg, b, h = drive.DriveConfig(), bridge(), ha.HeadingAssist()
            r = plan(cfg,'back')
            for i in range(11):
                clock.advance(.1)
                tick = (0xffffff00 + i*100) & 0xffffffff
                publish(b,i,-i*80,{'0':tick,'1':tick,'2':(65533+i)&65535,'16':(0xfffffffa+i)&0xffffffff})
                h.apply(clock(),{'back'},cfg,r,r,b,i==0)
                self.assertIsNone(h.reason)
            self.assertGreater(h.applied,0)
            for j in range(3):
                clock.advance(.095)
                row = values(i,-i*80,**{'0':tick,'1':tick,'2':(65533+i)&65535,'16':(0xfffffffa+i)&0xffffffff})
                rx = b.ops_link.accept(packet(b.ops_link.request(),row))
                self.assertEqual(rx is None,j==2)
                out = h.apply(clock(),{'back'},cfg,r,r,b,False)
            self.assertIsNotNone(h.reason)
            self.assertEqual(out,r)

    def test_online_display_and_recorded_state(self):
        clock = FakeClock()
        with gui_app(clock) as app:
            b = bridge()
            app.bridge = b
            publish(b,0,-179998,{'3':-9000000,'4':-8500000,'17':56,'18':122})
            app.ctrl = make_ctrl()[1]
            feed_healthy(app.ctrl)
            app.toggle_arm()
            self.assertTrue(app.armed)
            text, _ = ops_display.label(b)
            self.assertIn('四轮零速更新',text)
            self.assertIn('待标定',text)
            app.ops_label.configure(text=text+'    保向 保持 -5.99°  差速 -6')
            app.root.update_idletasks()
            self.assertLessEqual(app.root.winfo_reqwidth(), 1280)
            self.assertLessEqual(app.root.winfo_reqheight(), 800)
            state = {}
            app.recorder = SimpleNamespace(snapshot=lambda:{'accepting':True})
            app._record_event = lambda _, item: state.update(item)
            app._record_control_state()
            self.assertTrue(state['ops_assist']['enabled'])
            app.recorder = None
            clock.advance(.28)
            self.assertIn('过期',ops_display.label(b)[0])

    def test_real_gui_drive_safety(self):
        clock = FakeClock()
        with gui_app(clock) as app:
            br, ctrl = make_ctrl()
            app.bridge, app.ctrl = br, ctrl
            self.assertFalse(hasattr(app,'heading_box'))
            br.ops_v2 = False
            app.toggle_arm()
            self.assertFalse(app.armed)
            br.ops_v2, br.ops_link = True, ops_display.OpsLink()
            feed_healthy(ctrl)
            app.toggle_arm()
            self.assertFalse(app.armed)
            publish(br,0)
            app.toggle_arm()
            self.assertTrue(app.armed)
            self.assertIs(ctrl.ops_guard,app.binding)
            app.active = {'forward'}
            for i in range(14):
                feed_healthy(ctrl,rpm=20 if i else 0)
                publish(br,i,135*i)
                app._drive()
                clock.advance(.1)
            self.assertLess(app.heading.applied,0)
            self.assertLess(app.speeds['RF'],app.speeds['LF'])
            self.assertEqual(app.sent,drive.motor_targets(app.speeds,app.cfg))
            ctrl.motors[4].speed_at = clock() - .25
            publish(br,14,1710)
            app._drive()
            self.assertFalse(app.armed)
            self.assertEqual(app.speeds,ZERO)
            self.assertEqual({mid for mid,frame in br.frames if frame==x42s.FRAME_STOP},{1,2,3,4})
            app.active.clear()
            app._drive()
            self.assertIsNone(app.heading.ref)
            self.assertEqual(app.speeds,ZERO)
            app.keys.focused = lambda:False
            app._drive()
            self.assertFalse(app.armed)
            self.assertTrue(all(not x for x in app.sent.values()))

    def test_model_sweep(self):
        mean, worst, variation = self.simulate()
        self.assertLess(mean, .65)
        self.assertLess(worst, 1.)
        print(f'Heading model: 288 cases, mean RMS ratio {mean:.4f}, '
              f'worst {worst:.4f}, max trim variation {variation:.1f} rpm')

    def simulate(self):
        # Deliberately varied synthetic plants, not measurements of chassis accuracy.
        cases = itertools.product(sorted(ha.TRANSLATE), (.4,.8,1.4), (.08,.30), (0,1,2),
                                  (-1,1), (.50,1.40))
        results = []
        with fake_monotonic(FakeClock()) as clock:
            for action, gain, tau, lag, sign, disturbance in cases:
                cfg, b, h = drive.DriveConfig(strafe_rpm=80), bridge(), ha.HeadingAssist()
                r = plan(cfg, action)
                yaw = effect = energy = baseline = 0.
                delay = [0.] * lag
                previous = switches = 0
                for i in range(41):
                    clock.advance(.1)
                    noise = .035 * math.sin(i*2.5)
                    publish(b,i,round(1000*(yaw + noise)))
                    out = h.apply(clock(),{action},cfg,r,r,b,i==0)
                    self.assertIsNone(h.reason)
                    u = yaw_trim(out,r)
                    self.assertLessEqual(abs(u), 3)
                    energy += yaw**2
                    baseline += (i * .1 * disturbance)**2
                    switches += abs(previous - u)
                    previous = u
                    delay.append(u)
                    effect += (1. - math.exp(-.1/tau)) * (gain*delay.pop(0) - effect)
                    yaw += .1 * (effect + sign*disturbance)
                ratio = math.sqrt(energy / baseline)
                results.append((ratio, switches))
                self.assertLess(ratio, 1.)
        mean = sum(x[0] for x in results) / len(results)
        return mean, max(x[0] for x in results), max(x[1] for x in results)

    def recovery_model(self):
        # A 1 s cross-load, then 1 s unloaded or reversed, then 3 s to settle.
        # Different lag/gain/noise from the steady-disturbance model.
        cases = itertools.product(sorted(ha.TRANSLATE), (.55,1.1,1.65), (.15,.35),
                                  (1, 3), (-1,1), (0,-1))
        tails, changes, energy = [], [], []
        with fake_monotonic(FakeClock()) as clock:
            for action, gain, tau, lag, sign, phase in cases:
                b, h, cfg = bridge(), ha.HeadingAssist(), drive.DriveConfig()
                r = plan(cfg, action, 40)
                delay = [0.] * lag
                yaw = velocity = last = tv = total = 0.
                for i in range(51):
                    clock.advance(.1)
                    noise = .055*math.sin(i*1.7) + .024*math.sin(i*.39)
                    publish(b, i, round(1000*(yaw + noise)))
                    out = h.apply(clock(), {action}, cfg, r, r, b, i==0)
                    self.assertIsNone(h.reason)
                    u = yaw_trim(out,r)
                    total += yaw*yaw
                    tv += abs(u-last)
                    last = u
                    if i >= 40:
                        tails.append(abs(yaw))
                    delay.append(u)
                    velocity += (1. - math.exp(-.1/tau))*(gain*delay.pop(0) - velocity)
                    d = 1. if i<10 else phase if i<20 else 0.
                    yaw += .1*(velocity + sign*1.6*d)
                changes.append(tv)
                energy.append(math.sqrt(total/51))
        return max(tails), max(changes), sum(energy)/len(energy)

    def test_recovery(self):
        tail, variation, rms = self.recovery_model()
        print(f'Recovery model: 192 cases, final second max {tail:.4f} deg, '
              f'max trim variation {variation:.1f} rpm, mean RMS {rms:.4f} deg')
        self.assertLess(tail, .50)
        self.assertLess(variation, 17)

    def test_no_noise_chatter(self):
        with fake_monotonic(FakeClock()) as clock:
            cfg, b, h = drive.DriveConfig(), bridge(), ha.HeadingAssist()
            r = plan(cfg,'back')
            for i in range(120):
                clock.advance(.1)
                publish(b,i,round(170*math.sin(i)))
                self.assertEqual(h.apply(clock(),{'back'},cfg,r,r,b,i==0),r)
                self.assertIsNone(h.reason)

    def test_real_strafe_profile_and_fault_stop(self):
        clock = FakeClock()
        with gui_app(clock) as app:
            br, ctrl = make_ctrl()
            app.bridge, app.ctrl = br, ctrl
            br.ops_v2, br.ops_link = True, ops_display.OpsLink()
            feed_healthy(ctrl)
            clock.advance(.10)
            feed_healthy(ctrl)
            publish(br,0)
            app.toggle_arm()
            self.assertTrue(app.armed)
            app.active = {'right'}
            for i in range(30):
                if i and i%2==0:
                    feed_healthy(ctrl,rpm=12)
                    publish(br,i//2, -100*i)
                app._drive()
                if i==2:
                    self.assertEqual(app.speeds,{'LF':12,'RF':-4,'LR':-12,'RR':12})
                clock.advance(.05)
            self.assertGreater(app.heading.applied,0)
            self.assertLess(app.speeds['LF'],abs(app.speeds['LR']))
            self.assertLess(abs(app.speeds['RF']),app.speeds['RR'])
            br.wheel_timeout = True
            app._drive()
            self.assertFalse(app.armed)
            self.assertIsNone(app.heading.ref)
            self.assertEqual(app.speeds,ZERO)
            self.assertEqual({mid for mid,frame in br.frames if frame[:2]==b'\xfe\x98'}, {1,2,3,4})

if __name__=='__main__':
    unittest.main()
