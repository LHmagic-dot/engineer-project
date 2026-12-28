"""Exercise the two GUI timers in both orders, without a serial device."""

import unittest
from types import SimpleNamespace
from unittest.mock import patch

import x42s
from parallel_client import ParallelClient
from test_keyboard_drive import FakeClock, gui_app
from test_linked_main import linked
from test_parallel_client import status


class ConfirmationOrder(unittest.TestCase):
    @staticmethod
    def full(**extra):
        return status(mix=1, uack=1, jh=1, ymax=5000, xhost=1, **extra)

    def begin(self):
        sent = []
        c = ParallelClient(
            sent.append,
            lambda: "drive",
            axis_efforts=(650, 130, 130),
            keyboard_hold=True,
        )
        c.receive(self.full(), 0.0)
        c.sample(set(), False, 0.0)
        c.sample({1}, False, 0.01)
        self.assertEqual(sent, ["UBH\r"])
        return c, sent

    def test_pending_vector_can_only_release_current_axes_with_explicit_capability(self):
        for priority in (0, 1):
            c, sent = self.begin()
            c.receive(self.full(token=4, va=1, vd=1, sr=priority), .025)
            c.sample({0,1,2}, False, .03)
            c.tick(.04, prompt_edges=True)
            sent.clear()
            c.sample({1}, False, .05)
            c.tick(.05, prompt_edges=True)
            c.tick(.055, prompt_edges=True)
            self.assertEqual(sent, ["USM0000000400015A\r"] if priority else [])
            c.sample({0}, True, .06)
            c.tick(.06, prompt_edges=True)
            if priority:
                self.assertEqual(sent, ["USM0000000400015A\r","USM0000000400012D\r"])
            self.assertTrue(c.in_flight)
            self.assertEqual((c.sequence,c.last_send,c.last_vector),(1,.04,(650,130,130)))
            c.receive("USM,ok=1",.065)
            self.assertTrue(c.in_flight)
            c.receive("UK,V,00000004,0001",.07)
            c.tick(.075,prompt_edges=True)
            self.assertEqual(sent[-1],"UV000000040002-028A+0000+0000\r")

    def test_release_hint_neither_renews_nor_hides_missing_ack(self):
        c, sent = self.begin()
        c.receive(self.full(token=4,va=1,vd=1,sr=1),.025)
        c.tick(.04,prompt_edges=True)
        c.sample(set(),False,.05)
        c.tick(.05,prompt_edges=True)
        self.assertEqual(sent[-1],"USM0000000400012D\r")
        c.receive("USM,ok=1",.06)
        c.tick(.12,prompt_edges=True)
        c.tick(.161,prompt_edges=True)
        self.assertEqual(sent[-1],"US\r")
        self.assertFalse(c.busy())
        self.assertFalse(any(m.startswith("UV") for m in sent[2:]))

    def test_pre_request_replies_cannot_authorize_output(self):
        c, sent = self.begin()
        c.receive(self.full(token=3, va=1, vd=1), 0.005)
        c.tick(0.02, prompt_edges=True)
        self.assertEqual(sent, ["UBH\r"])
        self.assertEqual(c.phase, "arming")
        c.receive(self.full(token=4, va=1, vd=1), 0.03)
        c.tick(0.04, prompt_edges=True)
        self.assertIn("UV000000040001+0000+0082+0000\r", sent)

    def test_early_ack_cannot_release_a_vector(self):
        for kind in ("compact", "full"):
            with self.subTest(kind=kind):
                c, sent = self.begin()
                c.receive(self.full(token=4, va=1, vd=1), 0.025)
                c.tick(0.04, prompt_edges=True)
                sent.clear()
                ack = (
                    "UK,V,00000004,0001"
                    if kind == "compact"
                    else self.full(token=4, va=1, vd=1, seq=1)
                )
                c.receive(ack, 0.039)
                c.sample({0, 1}, True, 0.05)
                c.tick(0.06, prompt_edges=True)
                self.assertTrue(c.in_flight)
                self.assertEqual(sent, [])
                c.receive(ack, 0.07)
                c.tick(0.075, prompt_edges=True)
                self.assertEqual(sent, ["UV000000040002-028A+0082+0000\r"])

    def test_idle_sequence_must_be_in_sent_zero_range_across_wrap(self):
        c, sent = self.begin()
        c.receive(self.full(token=4, va=1, vd=1), 0.025)
        c.sequence = 65533
        c.tick(0.030)
        c.receive("UK,V,00000004,FFFE", 0.035)
        c.sample(set(), False, 0.047)
        c.tick(0.050)
        self.assertEqual(c.zero_sequence, 65535)
        c.receive("UK,V,00000004,FFFF", 0.06)
        c.tick(0.095)
        self.assertEqual(c.sequence, 0)
        sent.clear()
        for t, seq in ((0.096, 65534), (0.097, 1)):
            c.receive(
                self.full(token=4, va=1, vd=1, seq=seq, busy=0),
                t,
                sample_before_close=True,
            )
            c.sample(set(), False, t)
            c.tick(t)
            self.assertTrue(c.in_flight and c.busy())
        self.assertEqual(sent, [])
        c.receive(
            self.full(token=4, va=1, vd=1, seq=0, busy=0),
            0.105,
            sample_before_close=True,
        )
        c.sample(set(), False, 0.106)
        c.tick(0.107)
        self.assertEqual(sent, ["US\r"])
        self.assertFalse(c.busy())


class DisconnectedKeys(unittest.TestCase):
    def test_preview_is_a_live_readout_and_never_drives(self):
        with (
            patch("serial.Serial", side_effect=AssertionError("no hardware")),
            patch.object(x42s, "list_ports", return_value=[]),
            gui_app(FakeClock()) as app,
            patch.object(app.root, "focus_displayof", return_value=app.canvas),
            patch.object(
                app.mechanisms, "write", side_effect=AssertionError("no output")
            ),
        ):
            held = {87, 16, 74, 75, 76}
            app.keys.win = True
            app.mechanisms.key_down = held.__contains__
            app.keys.actions = lambda: {"forward"}

            def text():
                return [
                    app.canvas.itemcget(i, "text")
                    for i in app.canvas.find_all()
                    if app.canvas.type(i) == "text"
                ]

            def colors():
                return [
                    app.canvas.itemcget(i, "fill")
                    for i in app.canvas.find_withtag("axis_key")
                ]

            app.tick()
            self.assertIn("W + Shift + J + K + L", text())
            self.assertIn("识别到 5 键", text())
            self.assertEqual(colors(), ["#8cd8ff"] * 3)
            app.toggle_arm()
            held.remove(75)
            app.tick()
            self.assertIn("W + Shift + J + L", text())
            self.assertEqual(colors(), ["#8cd8ff", "#37474f", "#8cd8ff"])
            held.difference_update({87, 16})
            held.add(38)
            app.tick()
            self.assertIn("↑ + J + L", text())
            for focus, typing in ((True, True), (False, False)):
                app.keys.focused = lambda focus=focus: focus
                with (
                    patch("keyboard_drive.typing_focus", return_value=typing),
                    patch.object(
                        app.mechanisms,
                        "key_down",
                        side_effect=AssertionError("background poll"),
                    ),
                ):
                    app.tick()
                    self.assertIn("离线试键", text())
                    self.assertEqual(colors(), ["#37474f"] * 3)
            held.clear()
            app.keys.focused = lambda: True
            app.tick()
            self.assertIn("离线试键", text())
            self.assertFalse(app.armed or app.bridge or app.ctrl or app.unlock.pending)
            self.assertFalse(
                app.mechanisms.parallel.busy() or any(app.mechanisms.parallel.values)
            )
            self.assertFalse(any(app.speeds.values()) or any(app.sent.values()))

    def test_preview_does_not_arm_or_transfer_on_connect(self):
        with linked() as (app, p, br, ctrl, _clock, held, w, up):
            app.bridge = app.ctrl = None
            held.update((87, 16, 74, 75, 76))
            app._redraw()
            app.bridge, app.ctrl = br, ctrl
            app._reset_speed_profile()
            app._redraw()
            self.assertFalse(
                any(
                    "识别到" in app.canvas.itemcget(i, "text")
                    for i in app.canvas.find_all()
                    if app.canvas.type(i) == "text"
                )
            )
            app.toggle_arm()
            self.assertFalse(app.armed or app.unlock.pending or p.parallel.busy())
            held.clear()
            up()
            self.assertFalse(app.armed or p.parallel.busy())
            self.assertFalse(any(q.startswith(("UB", "UV", "UE", "UR")) for q in w))


class WriteTiming(unittest.TestCase):
    def attach(self, bridge, interrupt):
        # Invoke the production serializer with a fake sink and suspend once
        # between the outer checks and actually obtaining the write lock.
        class Pause:
            fired = held = False

            def __enter__(self):
                if self.held:
                    raise AssertionError("recursive serial write")
                self.held = True
                if not self.fired:
                    self.fired = True
                    interrupt()

            def __exit__(self, *exc):
                self.held = False

        out = []
        bridge._wlock = Pause()
        bridge.ser = SimpleNamespace(
            write=lambda data: out.append(data.decode("ascii")) or len(data)
        )
        for symbol in ("_write", "write_guarded", "send", "_record", "_handle_line"):
            method = getattr(x42s.SlcanBridge, symbol, None)
            if method:
                setattr(bridge, symbol, method.__get__(bridge))
        return out

    def test_axis_revalidates_session_and_limit_seen_inside_writer(self):
        for edge in (
            "token",
            "idle",
            "limit",
            "fault",
            "stale",
            "busy_start",
            "limit_start",
        ):
            with self.subTest(edge=edge), linked() as ctx:
                app, p, br, _ctrl, c, held, _w, up = ctx
                app.toggle_arm()
                held.add(75)
                if not edge.endswith("_start"):
                    up()
                    up(token=2, va=1, vd=1)

                def interrupt(br=br, edge=edge, c=c):
                    at, s = br.mechanism_status
                    if edge == "token":
                        s = s.replace("token=00000002", "token=00000003")
                    if edge == "idle":
                        s = (
                            s.replace("va=1", "va=0")
                            .replace("vd=1", "vd=0")
                            .replace("busy=1", "busy=0")
                            .replace("vm=02", "vm=00")
                        )
                    if edge.startswith("limit"):
                        s = s.replace("pos=00", "pos=02")
                    if edge == "busy_start":
                        s = s.replace("busy=0", "busy=1")
                    if edge == "fault":
                        s = s.replace("fault=0", "fault=1")
                    if edge == "stale":
                        at = c() - 0.51
                    self.assertNotEqual((at, s), br.mechanism_status)
                    br.mechanism_status = (at, s)

                out = self.attach(br, interrupt)
                if edge.endswith("_start"):
                    up(0.023)
                else:
                    up(0.048, token=2, va=1, vd=1, seq=1, vm="02")
                self.assertFalse(
                    any(s.startswith(("UB", "UV", "UR")) for s in out), out
                )
                self.assertIn("US\r", out)
                self.assertFalse(p.parallel.busy() or app.armed)

    def test_negative_driver_ack_between_ui_polls_preempts_motion(self):
        for code in (0xF3, 0xF6, 0xFE):
            with (
                self.subTest(code=code),
                linked() as (app, p, _br, ctrl, _c, held, w, up),
            ):
                app.toggle_arm()
                held.add(76)
                w.clear()
                ctrl._on_frame(2 << 8, bytes((code, 0xEE, x42s.CHECK)))
                # A later good reply is telemetry, not an instruction to resume.
                ctrl._on_frame(2 << 8, bytes((code, 0x02, x42s.CHECK)))
                up(0.025)
                self.assertFalse(any(q.startswith(("UB", "UV", "UR")) for q in w), w)
                self.assertFalse(app.armed or p.parallel.busy())
                held.clear()
                up(0.06)
                self.assertFalse(app.armed)
                app.toggle_arm()
                self.assertTrue(app.armed)

    def test_worker_cannot_refresh_an_old_speed_with_a_new_sample(self):
        # The keyboard lease must change under the same lock as the target.
        for sign in ("forward", "release"):
            with self.subTest(sign=sign), linked() as ctx:
                app, _p, br, ctrl, c, _held, w, up = ctx
                app.toggle_arm()
                app.keys.actions = lambda: {"forward"}
                up(0.03)
                app.tick()
                up(0.065)
                app.tick()
                self.assertTrue(any(app.sent.values()))
                br.clear()
                prior = ctrl._lock

                class Handoff:
                    def __enter__(self, ctrl=ctrl, prior=prior, c=c):
                        ctrl._lock = prior
                        # Suspend just before the motor lock, interleave the 10 Hz worker.
                        c.advance(0.077)
                        ctrl._refresh_locked(c())

                    def __exit__(self, *args):
                        pass

                ctrl._lock = Handoff()
                app.keys.actions = lambda sign=sign: (
                    {sign} if sign == "forward" else set()
                )
                c.advance(0.055)
                app.tick()
                self.assertFalse(
                    any(v for _, v in br.speed_frames()), br.speed_frames()
                )
                self.assertFalse(app.armed)
                self.assertIn("US\r", w)

    def test_single_wheel_test_also_expires_on_a_stalled_ui(self):
        with linked() as (app, _p, br, ctrl, c, _held, _w, _up):
            app.test_one("LF")
            app.tick()
            self.assertTrue(app.test_wheel and any(app.sent.values()))
            br.clear()
            c.advance(0.131)
            ctrl._refresh_locked(c())
            self.assertFalse(any(v for _, v in br.speed_frames()), br.speed_frames())
            app.tick()
            self.assertFalse(app.armed or app.test_wheel)

    def test_unsent_start_does_not_create_an_emergency_fault_on_proved_idle_axes(self):
        for start in ("keys", "mouse"):
            for change in (
                "limit",
                "fault",
                "already_active",
                "busy",
                "stale",
                "token",
            ):
                with self.subTest(start=start, change=change), linked() as ctx:
                    app, p, br, _ctrl, clock, h, _w, up = ctx
                    app.toggle_arm()

                    def during_write(br=br, clock=clock, change=change):
                        at, s = br.mechanism_status
                        if change == "limit":
                            s = s.replace("pos=00", "pos=02")
                        if change == "fault":
                            s = s.replace("fault=0", "fault=1")
                        if change == "already_active":
                            s = s.replace("va=0", "va=1").replace("vd=0", "vd=1")
                        if change == "busy":
                            s = s.replace("busy=0", "busy=1")
                        if change == "stale":
                            at = clock() - 0.51
                        if change == "token":
                            s = s.replace("token=00000000", "token=00000044")
                        self.assertNotEqual((at, s), br.mechanism_status)
                        br.mechanism_status = (at, s)

                    out = self.attach(br, during_write)
                    if start == "keys":
                        h.add(75)
                        up(0.026)
                    else:
                        p.press(1, 1, SimpleNamespace(instate=lambda _: False))
                    self.assertTrue(br._wlock.fired)
                    self.assertFalse(app.armed or p.parallel.busy() or p.mouse_session)
                    self.assertFalse(
                        any(q.startswith(("UB", "UV", "UR")) for q in out), out
                    )
                    self.assertEqual("UX\r" in out, change != "limit", out)
                    self.assertIn("US\r", out)
                    self.assertEqual(
                        {int(q[6]) for q in out if q[10:12] == "FE"}, {1, 2, 3, 4}
                    )
                    self.assertFalse(
                        any(m.target_rpm for m in app.ctrl.motors.values())
                    )

    def test_live_session_refusal_keeps_hard_emergency(self):
        with linked() as (app, p, br, _ctrl, _c, h, _w, up):
            app.toggle_arm()
            h.add(75)
            up()
            up(token=2, va=1, vd=1)
            self.assertTrue(p.parallel.busy())

            def reject_direction():
                at, s = br.mechanism_status
                br.mechanism_status = (at, s.replace("pos=00", "pos=02"))

            out = self.attach(br, reject_direction)
            up(0.048, token=2, va=1, vd=1, seq=1, vm="02")
            self.assertFalse(app.armed or p.parallel.busy())
            self.assertIn("UX\r", out)
            self.assertIn("US\r", out)
            self.assertFalse(any(q.startswith(("UB", "UV", "UR")) for q in out))

    def test_revalidate_after_waiting_to_write(self):
        for part in ("start", "renew", "wheel", "refresh"):
            for delay in ("age", "reject", "driver", "lost"):
                with self.subTest(part=part, delay=delay), linked() as ctx:
                    app, p, br, ctrl, c, held, _w, up = ctx
                    app.toggle_arm()
                    if part == "renew":
                        held.add(75)
                        up()
                        up(token=2, va=1, vd=1)
                    elif part == "start":
                        held.add(75)
                    else:
                        app.keys.actions = lambda: {"forward"}
                        app.tick()
                        # Without a fresh pair of zero readings this start is
                        # filtered for longer. Wait for a nonzero ramp sample.
                        c.advance(0.090)
                        if part == "refresh":
                            app.tick()
                            self.assertTrue(
                                any(m.target_rpm for m in ctrl.motors.values())
                            )

                    def fault(delay=delay, c=c, br=br, ctrl=ctrl):
                        if delay == "age":
                            c.advance(0.131)
                        elif delay == "reject":
                            br.errors += 1
                        elif delay == "driver":
                            ctrl.motors[1].status_m |= 4
                        else:
                            br.encoder_link._version += 1

                    out = self.attach(br, fault)
                    if part == "renew":
                        up(0.042, token=2, va=1, vd=1, seq=1, vm="02")
                    elif part == "start":
                        up(0.025)
                    elif part == "refresh":
                        ctrl._refresh_locked(c())
                        app.tick()
                    else:
                        app.tick()
                    self.assertTrue(br._wlock.fired)
                    self.assertFalse(
                        any(
                            q.startswith(("UV", "UB", "UR")) or q[10:12] == "F6"
                            for q in out
                        ),
                        out,
                    )
                    self.assertEqual(
                        {int(s[6]) for s in out if s[10:12] == "FE"}, {1, 2, 3, 4}, out
                    )
                    self.assertIn("US\r", out)
                    self.assertFalse(
                        app.armed or p.parallel.busy() or p.parallel.in_flight
                    )
                    self.assertFalse(any(m.target_rpm for m in ctrl.motors.values()))

    def test_recent_inputs_still_pass_the_actual_writer(self):
        with linked() as (app, p, br, _ctrl, c, held, _w, up):
            app.toggle_arm()
            out = self.attach(br, lambda: c.advance(0.027))
            held.add(75)
            up(0.020)
            up(0.023, token=2, va=1, vd=1)
            app.keys.actions = lambda: {"forward"}
            app.tick()
            up(0.053, token=2, va=1, vd=1, seq=1, vm="02")
            app.tick()
            self.assertTrue(app.armed and p.parallel.busy())
            self.assertIn("UBH\r", out)
            self.assertIn("UV000000020001+0000+0082+0000\r", out)
            self.assertEqual({int(s[6]) for s in out if s[10:12] == "F6"}, {1, 2, 3, 4})
            app.toggle_arm()
            self.assertIn("US\r", out)
            self.assertEqual({int(s[6]) for s in out if s[10:12] == "FE"}, {1, 2, 3, 4})

    def test_ok_packet_cannot_hide_intervening_rejection(self):
        with linked() as (app, p, br, _ctrl, _c, held, w, up):
            app.toggle_arm()
            br._record = lambda *args: None
            x42s.SlcanBridge._handle_line(
                br, br.mechanism_status[1].replace("ok=1", "ok=0")
            )
            held.add(75)
            w.clear()
            up()
            self.assertFalse(app.armed or p.parallel.busy())
            self.assertFalse(any(q.startswith(("UB", "UV", "UR")) for q in w))
            held.clear()
            up()
            self.assertFalse(app.armed)
            app.toggle_arm()
            self.assertTrue(app.armed)


class TimerOrder(unittest.TestCase):
    def test_stall_while_sampling_cannot_launch_or_renew_motion(self):
        # Interrupt *inside* a key scan, including on the very first command
        # when there is no previous nonzero lease to expire yet.
        for phase in ("start", "run", "wheel", "mouse"):
            with self.subTest(phase=phase), linked() as ctx:
                app, p, br, _ctrl, clock, held, w, up = ctx
                app.toggle_arm()
                if phase == "run":
                    held.add(75)
                    up()
                    up(token=2, va=1, vd=1)
                if phase == "wheel":
                    app.keys.actions = lambda: {"forward"}
                    app.tick()
                    clock.advance(0.05)
                br.clear()
                w.clear()

                def slow_keys(vk, clock=clock):
                    if vk == 16:
                        clock.advance(0.131)
                    return vk == 75

                def pause(result, clock=clock):
                    clock.advance(0.131)
                    return result

                if phase == "wheel":
                    app.keys.actions = lambda: pause({"forward"})
                    app.tick()
                elif phase == "mouse":
                    p.press(2, 1, SimpleNamespace(instate=lambda _: pause(False)))
                else:
                    p.key_down = slow_keys
                    if phase == "run":
                        up(0.045, token=2, va=1, vd=1, seq=1, vm="02")
                    else:
                        up()
                self.assertFalse(
                    any(q.startswith(("UB", "UV", "UX", "UR")) for q in w), w
                )
                self.assertFalse(
                    any(v for _, v in br.speed_frames()), br.speed_frames()
                )
                self.assertFalse(app.armed or p.parallel.busy())
                self.assertIn("US\r", w)
                self.assertEqual(
                    {i for i, f in br.frames if f == x42s.FRAME_STOP}, {1, 2, 3, 4}
                )

    def test_wheel_lease_uses_beginning_of_poll(self):
        with linked() as (app, _p, br, ctrl, c, _held, _w, _up):
            app.toggle_arm()
            app.keys.actions = lambda: {"forward"}
            app.tick()
            c.advance(0.041)

            def actions():
                c.advance(0.065)
                return {"forward"}

            app.keys.actions = actions
            app.tick()
            self.assertTrue(app.armed and any(app.sent.values()))
            br.clear()
            c.advance(0.056)
            ctrl._refresh_locked(c())
            self.assertFalse(any(v for _, v in br.speed_frames()))
            self.assertTrue(app.binding.input_expired())
            self.assertEqual(
                {i for i, f in br.frames if f == x42s.FRAME_STOP}, {1, 2, 3, 4}
            )

    def test_joint_guard_checks_after_sampling_again(self):
        for problem in ("reject", "lost_focus", "link"):
            with (
                self.subTest(problem=problem),
                linked() as (app, p, br, _ctrl, _clock, _held, w, up),
            ):
                app.toggle_arm()

                def read(vk, problem=problem, br=br, p=p, app=app):
                    if vk == 16:
                        if problem == "reject":
                            br.errors += 1
                        elif problem == "link":
                            br.encoder_link._version += 1
                        else:
                            app.keys.focused = lambda: False
                            p.foreground = lambda _win: False
                    return vk == 75

                p.key_down = read
                w.clear()
                up()
                self.assertFalse(any(q.startswith(("UB", "UV", "UR")) for q in w), w)
                self.assertFalse(app.armed or p.parallel.busy())

    def test_en1_reports_mcu_phase_without_inventing_motion(self):
        with linked() as (app,p,br,ctrl,c,held,w,up):
            app.toggle_arm()
            held.update(map(ord,"JKL"))
            up(sr=1)
            up(token=4,va=1,vd=1,sr=1)
            for js,label in ((1,"预检"),(3,"使能中"),(6,"缓停"),(7,"等停稳"),(8,"停机确认")):
                up(.03,token=4,va=1,vd=1,seq=p.parallel.sequence,vm="07",sr=1,js=js,zw=6)
                message=p.main_status()
                self.assertIn("J 回转 "+label,message)
                self.assertIn("K 升降 等停稳",message)
                self.assertIn("L 伸缩 等停稳",message)
            up(.03,token=4,va=1,vd=1,seq=p.parallel.sequence,vm="07",sr=1,js=5,zw=0)
            self.assertIn("J 回转 请求＋",p.main_status())
            self.assertTrue(app.armed)
            self.assertFalse(any(s.startswith(("US","UX","UT","UR")) for s in w))
            from mechanism_client import parse_status
            for x in ("js=12","js=-1","zw=8","sr=2","zw=3,zw=5"):
                self.assertIsNone(parse_status(status()+","+x))

    def test_main_status_distinguishes_ack_wait_stop_hold_and_fault(self):
        with linked() as (app, p, _br, _ctrl, c, held, w, up):
            app.toggle_arm()
            held.add(75)
            up()
            self.assertIn("K 升降 等确认", p.main_status())
            up(token=2, va=1, vd=1)
            held.update((74, 16))
            up(0.024, token=2, va=1, vd=1, seq=0, vm="02")
            self.assertIn("J 回转 等回包", p.main_status())
            self.assertIn("K 升降 请求＋", p.main_status())
            self.assertFalse(any(q.startswith("UV000000020002") for q in w))
            up(0.023, token=2, va=1, vd=1, seq=1, vm="02")
            self.assertIn("J 回转 请求－", p.main_status())
            held.clear()
            up(0.022, token=2, va=1, vd=1, seq=2, vm="03")
            up(0.024, token=2, va=1, vd=1, seq=3, vm="02", mask="05", jh=2)
            self.assertIn("J 回转 保持", p.main_status())
            self.assertIn("K 升降 等停", p.main_status())
            self.assertTrue(app.armed)
            up(0.027, token=2, va=1, vd=1, seq=3, vm="00", busy=0)
            self.assertFalse(p.parallel.busy())
            self.assertIn("等待退出", p.main_status())
            held.add(75)
            c.advance(0.022)
            p.tick()
            self.assertIn("松开", p.main_status())
            self.assertTrue(app.armed)
            up(0.021, fault=1)
            self.assertFalse(app.armed)
            self.assertIn("故障锁定", app._banner()[0])
            self.assertNotIn("UR\r", w)

    def test_recording_marks_requests_held_back_by_a_pending_ack(self):
        with linked() as (app, p, _br, _ctrl, _clock, held, _w, up):
            app.toggle_arm()
            held.add(75)
            up()
            up(token=2, va=1, vd=1)
            held.add(74)
            up(0.022, token=2, va=1, vd=1, seq=0, vm="02")
            entries = []
            app.recorder = SimpleNamespace(
                snapshot=lambda: {"accepting": True},
                record=lambda k, d: entries.append((k, d)) or True,
            )
            app._record_control_state()
            app._record_control_state()
            self.assertEqual(len(entries), 1)
            k, s = entries[0]
            self.assertEqual(k, "control_state")
            self.assertEqual(s["axis_request"], [650, 130, 0])
            self.assertEqual(s["axis_sent"], [0, 130, 0])
            self.assertTrue(s["axis_ack_pending"])
            self.assertFalse(s["axis_release_required"])
            up(0.025, token=2, va=1, vd=1, seq=1, vm="02")
            app._record_control_state()
            self.assertEqual(entries[-1][1]["axis_sent"], [650, 130, 0])
            up(0.021, token=2, va=1, vd=1, seq=2, vm="03")
            app._record_control_state()
            self.assertFalse(entries[-1][1]["axis_ack_pending"])
            app.toggle_arm()
            app._record_control_state()
            self.assertIsNone(entries[-1][1]["axis_sent"])
            self.assertFalse(p.release_required)
            app.recorder = None

    def test_added_axes_do_not_wait_for_periodic_keepalive(self):
        with linked() as (app, p, _br, _ctrl, _c, held, w, up):
            app.toggle_arm()
            held.add(75)
            up()
            up(token=2, va=1, vd=1)
            held.update((74, 76, 16))
            w.clear()
            up(0.029, token=2, va=1, vd=1, seq=1, vm="02")
            self.assertEqual(
                [s for s in w if s.startswith("UV")],
                ["UV000000020002-028A+0082-0082\r"],
            )
            # Keeping the chord, including dropping Shift, sends no duplicates.
            held.discard(16)
            w.clear()
            up(0.026, token=2, va=1, vd=1, seq=2, vm="07")
            self.assertFalse(any(s.startswith("UV") for s in w))
            self.assertEqual(p.parallel.values, [-650, 130, -130])
            # K is released immediately. A negative edge cannot bypass ACK.
            held.discard(75)
            up(0.02, token=2, va=1, vd=1, seq=2, vm="07")
            self.assertIn("UV000000020003-028A+0000-0082\r", w)
            held.update((75, 16))
            w.clear()
            up(0.02, token=2, va=1, vd=1, seq=2, vm="07")
            self.assertFalse(any(s.startswith("UV") for s in w))
            up(0.016, token=2, va=1, vd=1, seq=3, vm="07")
            self.assertIn("UV000000020004-028A-0082-0082\r", w)
            self.assertTrue(app.armed and p.parallel.linked)
            self.assertFalse(any(q.startswith(("UX", "UR", "US")) for q in w))

    def test_tap_released_before_ack_is_never_queued(self):
        with linked() as (app, p, _br, _ctrl, _c, held, w, up):
            app.toggle_arm()
            held.add(75)
            up()
            up(token=2, va=1, vd=1)
            w.clear()
            held.update((74, 16))
            up(0.021, token=2, va=1, vd=1, seq=0, vm="02")
            held.clear()
            held.add(75)
            up(0.02, token=2, va=1, vd=1, seq=1, vm="02")
            self.assertEqual(p.parallel.values, [0, 130, 0])
            self.assertEqual(
                [s for s in w if s.startswith("UV")],
                ["UV000000020002+0000+0082+0000\r"],
            )
            self.assertTrue(p.parallel.in_flight and app.armed)

    def test_zero_reply_and_new_key_same_cycle(self):
        for key in "KL":
            with self.subTest(key=key), linked() as ctx:
                app, p, _br, _ctrl, _clock, held, w, up = ctx
                app.toggle_arm()
                held.add(ord(key))
                up()
                up(token=2, va=1, vd=1)
                held.clear()
                up(0.025, token=2, va=1, vd=1, seq=1, vm="02" if key == "K" else "04")
                self.assertEqual(p.parallel.zero_sequence, 2)
                # U? proving stop and new Shift+key arrive in the same timer turn.
                held.update((ord(key), 16))
                w.clear()
                up(0.05, token=2, va=1, vd=1, seq=2, vm="00", busy=0)
                self.assertFalse(p.release_required)
                self.assertTrue(app.armed and p.parallel.linked)
                self.assertEqual(
                    p.parallel.values, [0, -130, 0] if key == "K" else [0, 0, -130]
                )
                commands = [x for x in w if not x.startswith("U?")]
                self.assertEqual(
                    commands,
                    [
                        "UV000000020003+0000"
                        + ("-0082+0000\r" if key == "K" else "+0000-0082\r")
                    ],
                )

    def test_clean_keyboard_close_accepts_new_edge_after_exit_ack(self):
        for key in "JKL":
            with (
                self.subTest(key=key),
                linked() as (app, p, _br, _ctrl, _clock, h, w, up),
            ):
                app.toggle_arm()
                h.add(ord(key))
                up()
                up(token=2, va=1, vd=1)
                h.clear()
                up(0.022, token=2, va=1, vd=1, seq=1, vm=f"{1 << 'JKL'.index(key):02X}")
                w.clear()
                up(0.047, token=2, va=1, vd=1, seq=2, vm="00", busy=0)
                self.assertEqual([q for q in w if not q.startswith("U?")], ["US\r"])
                self.assertFalse(p.parallel.busy())
                h.update((ord(key), 16))
                w.clear()
                up(0.022, token=2, va=0, busy=0)
                self.assertFalse(p.release_required)
                self.assertEqual([q for q in w if not q.startswith("U?")], ["UBH\r"])
                up(0.023, token=3, va=1, vd=1)
                self.assertTrue(app.armed and p.parallel.busy())
                self.assertTrue(w[-1].startswith("UV000000030001"))
                self.assertEqual(
                    p.parallel.values["JKL".index(key)], -650 if key == "J" else -130
                )

    def test_no_carry_through_late_or_unconfirmed_exit(self):
        for stop in (
            "stale_status",
            "still_active",
            "limit",
            "timeout",
            "unacked_zero",
        ):
            with self.subTest(case=stop), linked() as (app, p, _br, _ctrl, c, h, w, up):
                app.toggle_arm()
                h.add(75)
                up()
                up(token=2, va=1, vd=1)
                h.clear()
                up(0.022, token=2, va=1, vd=1, seq=1, vm="02")
                if stop == "unacked_zero":
                    # Earlier zero is proved idle, but a later zero is in flight.
                    up(0.047, token=2, va=1, vd=1, seq=2, vm="02")
                    self.assertTrue(p.parallel.in_flight)
                if stop == "timeout":
                    # No neutral sample between expiry and the next heartbeat.
                    # A fresh physical edge after a new neutral is a different case.
                    h.update((75, 16))
                    c.advance(0.122)
                up(0.047, token=2, va=1, vd=1, seq=2, vm="00", busy=0)
                self.assertFalse(p.parallel.busy())
                h.update((75, 16))
                w.clear()
                if stop == "stale_status":
                    c.advance(0.024)
                    p.tick()
                elif stop == "still_active":
                    up(0.025, token=2, va=1, vd=1, seq=2, busy=0)
                elif stop == "limit":
                    up(0.025, token=2, va=0, neg="02")
                else:
                    up(0.025, token=2, va=0)
                up(0.02, token=2, va=0)
                self.assertFalse(p.parallel.busy())
                self.assertFalse(any(q.startswith(("UB", "UV", "UR")) for q in w), w)

    def test_confirmed_idle_still_closes_immediately(self):
        with linked() as (app, p, _br, _ctrl, _clock, held, w, up):
            app.toggle_arm()
            held.add(75)
            up()
            up(token=2, va=1, vd=1)
            held.clear()
            up(0.024, token=2, va=1, vd=1, seq=1, vm="02")
            w.clear()
            up(0.04, token=2, va=1, vd=1, seq=2, busy=0)
            self.assertFalse(p.parallel.busy())
            self.assertEqual([x for x in w if not x.startswith("U?")], ["US\r"])
            self.assertTrue(app.armed)
            up(token=2)
            self.assertFalse(any(x.startswith(("UB", "UV", "UR", "UX")) for x in w))

    def test_idle_proof_must_not_ack_a_later_vector(self):
        with linked() as (app, p, _br, _ctrl, _clock, held, w, up):
            app.toggle_arm()
            held.add(75)
            up()
            up(token=2, va=1, vd=1)
            held.clear()
            up(0.025, token=2, va=1, vd=1, seq=1, vm="02")
            up(0.045, token=2, va=1, vd=1, seq=2, vm="02")
            self.assertTrue(p.parallel.in_flight and p.parallel.sequence == 3)
            held.add(76)
            w.clear()
            up(0.05, token=2, va=1, vd=1, seq=2, vm="00", busy=0)
            self.assertFalse(any(s.startswith("UV") for s in w))
            up(0.025, token=2, va=1, vd=1, seq=3, vm="00", busy=0)
            self.assertIn("UV000000020004+0000+0000+0082\r", w)

    def test_axis_timer_checks_wheel_session_before_start_and_renewal(self):
        for phase in ("start", "run", "mouse"):
            for problem in (
                "serial",
                "wheel_expiry",
                "wheel_fault",
                "link_change",
                "stale_speed",
            ):
                with self.subTest(phase=phase, problem=problem), linked() as ctx:
                    app, p, br, ctrl, clock, held, w, up = ctx
                    app.toggle_arm()
                    held.add(75)
                    if phase == "run":
                        up()
                        up(token=2, va=1, vd=1)
                        self.assertTrue(any(q.startswith("UV") for q in w))
                    w.clear()
                    br.clear()
                    if problem == "serial":
                        br.errors += 1
                    elif problem == "wheel_expiry":
                        br.wheel_timeout = True
                    elif problem == "wheel_fault":
                        ctrl.motors[1].status_m |= 4
                    elif problem == "link_change":
                        br.encoder_link._version += 1
                    else:
                        ctrl.motors[2].speed_at = clock() - 0.25
                    clock.advance(0.05)
                    if phase == "run":
                        br.mechanism_ack = (clock(), "UK,V,00000002,0001")
                    if phase == "mouse":
                        held.clear()
                        p.press(2, 1, SimpleNamespace(instate=lambda _: False))
                    else:
                        p.tick()
                    self.assertFalse(
                        any(q.startswith(("UB", "UV", "UE", "UR")) for q in w), w
                    )
                    self.assertFalse(app.armed or p.parallel.busy())
                    self.assertIn("US\r", w)
                    self.assertEqual(
                        {i for i, f in br.frames if f == x42s.FRAME_STOP}, {1, 2, 3, 4}
                    )
                    if phase == "run":
                        self.assertIn("UX\r", w)
                    held.add(75)
                    br.wheel_timeout = False
                    w.clear()
                    up()
                    app.tick()
                    self.assertFalse(app.armed or p.parallel.busy())
                    self.assertFalse(
                        any(q.startswith(("UB", "UV", "UE", "UR")) for q in w)
                    )


if __name__ == "__main__":
    unittest.main()
