"""Main-window EN1 interlock. All I/O and physical key state are simulated."""

import contextlib
import unittest
from unittest.mock import patch

import x42s
from encoder_link import EncoderLink
from test_encoder_manual import en
from test_keyboard_drive import FakeClock, feed_healthy, gui_app, make_ctrl
from test_parallel_client import status


@contextlib.contextmanager
def linked(ready="07", enabled=True):
    clock = FakeClock()
    with (
        patch("serial.Serial", side_effect=AssertionError("no hardware")),
        patch.object(x42s, "list_ports", return_value=[]),
        gui_app(clock) as app,
    ):
        br, ctrl = make_ctrl()
        br.encoder_v1 = True
        br.ops_v2 = False
        br.encoder_link = EncoderLink()
        br.errors = 0
        app.bridge, app.ctrl = br, ctrl
        app._reset_speed_profile()
        axes = app.mechanisms
        held = set()
        axes.key_down = lambda vk: vk in held
        axes.foreground = lambda win: win is app.root
        writes = []
        br._write = writes.append

        def update(dt=0.04, mask=ready, on=True, **extra):
            clock.advance(dt)
            feed_healthy(ctrl, status_m=1 if on else 0)
            br.encoder_link.accept(
                en(
                    br.encoder_link,
                    round(1000 * clock()),
                    "F,F,F,F,F,1" if on else "F,F,F,0,F,0",
                )
            )
            flags = {
                "ready": mask,
                "mix": 1,
                "uack": 1,
                "ymax": 5000,
                "jh": 1,
                "xhost": 1,
            }
            flags.update(extra)
            br.mechanism_status = (clock(), status(**flags))
            axes.tick()

        with patch.object(app.root, "focus_displayof", return_value=app.canvas):
            update(on=enabled)
            yield app, axes, br, ctrl, clock, held, writes, update


class MeasuredTimingTest(unittest.TestCase):
    def test_released_wheel_feedback_is_live_and_read_only(self):
        with linked() as (app, panel, br, ctrl, clock, held, writes, update):
            app.armed = True
            app.active = set()
            app._wheel_release = clock()

            def sample(dt):
                clock.advance(dt)
                feed_healthy(ctrl)
                br.encoder_link.accept(en(br.encoder_link, round(clock() * 1000)))

            self.assertIn("缓停", app._wheel_status())
            sample(.08)
            self.assertIn("缓停", app._wheel_status())
            sample(.10)
            initial = writes[:]
            self.assertEqual("四轮反馈稳定", app._wheel_status())
            self.assertEqual(writes, initial)
            # One moving encoder invalidates a still mask from an earlier poll.
            from test_keyboard_drive import feed_position, feed_speed
            clock.advance(.09)
            feed_position(ctrl, 2, 70)
            self.assertIn("ID 2", app._wheel_status())
            feed_speed(ctrl, 4, 1)
            self.assertIn("缓停", app._wheel_status())
            sample(.10)
            sample(.10)
            clock.advance(.01)
            br.encoder_link.accept(en(br.encoder_link,round(clock()*1000),"F,F,F,F,B,1"))
            self.assertIn("ID 3", app._wheel_status())
            version = br.encoder_link._version
            clock.advance(.24)
            self.assertNotIn("稳定", app._wheel_status())
            self.assertEqual(version, br.encoder_link._version)
            app._set_armed(False)
            self.assertIsNone(app._wheel_release)
            self.assertEqual(app._wheel_status(), app.sync.status())

    def test_past_en1_proof_cannot_back_a_new_stop(self):
        with linked() as (app, panel, br, ctrl, clock, held, writes, update):
            app.armed = True
            app.active = set()
            app._wheel_release = clock()
            original = writes[:]
            for dt in (.08, .10):
                clock.advance(dt)
                feed_healthy(ctrl)
            self.assertNotIn("稳定", app._wheel_status())
            self.assertEqual(writes, original)
            clock.advance(.01)
            br.encoder_link.accept(en(br.encoder_link, round(clock() * 1000)))
            self.assertIn("稳定", app._wheel_status())
            app.active = {"forward"}
            self.assertEqual(app._wheel_status(), app.sync.status())
            self.assertEqual(writes, original)

    def test_measured_release_returns_one_observation_per_reversing_axis(self):
        from linked_unlock import ReversalHint
        hint = ReversalHint(measured=True)
        self.assertFalse(hint.sample([650, 130, 0], 0.0))
        self.assertFalse(hint.sample([0, 0, 0], 1.0))
        self.assertFalse(hint.sample([-650, -130, 130], 1.067))
        self.assertFalse(hint.sample([-650, -130, 130], 1.34, waiting=1, received=1.330))
        events = hint.sample([0, 0, 0], 1.624)
        self.assertEqual(events, [
            dict(axis="J", risk=True, hold_ms=557, gap_ms=67, last_wait_ms=294),
            dict(axis="K", risk=False, hold_ms=557, gap_ms=67, last_wait_ms=None)])
        self.assertFalse(hint.sample([0, 0, 0], 1.635))

    def test_logged_reversal_never_delays_or_appends_a_command(self):
        with linked() as (app, panel, br, ctrl, clock, held, writes, update):
            reports = []
            def log(kind, data):
                if kind == "reversal_timing":
                    reports.append((data, writes[-1]))
            update(sr=1, zw=0, js=9)
            app.toggle_arm()
            held.update(map(ord, "JKL"))
            update(sr=1,zw=0,js=5)
            def poll():
                update(.04, token=2, va=1, vd=1, seq=panel.parallel.sequence, vm="07",
                       sr=1,zw=0,js=5)
            poll()
            for _ in range(17):
                poll()
            held.clear()
            poll()
            poll()
            held.update((16,74,75,76))
            for _ in range(11):
                poll()
            with patch.object(app, "_record_event", log):
                held.clear()
                poll()
                poll()
            self.assertEqual([d["axis"] for d,line in reports],list("JKL"))
            self.assertTrue(all(d["risk"] for d,line in reports))
            self.assertTrue(all(line.endswith("+0000+0000+0000\r") for d,line in reports))
            self.assertFalse(any(x.startswith(("UX", "UR", "US")) for x in writes))
            self.assertTrue(app.armed)
            self.assertFalse(any(panel.parallel.values))

    def test_encoder_still_mask_identifies_only_pending_wheels_without_arm(self):
        from encoder_link import EncoderLink
        for mask, pending in (("B", "3"), ("6", "1、4"), ("0", "1、2、3、4")):
            link = EncoderLink()
            link.accept(en(link, 50, "F,F,F,F," + mask + ",1"))
            text, permit = link.check(start=True)
            self.assertIsNone(permit)
            self.assertIn("ID " + pending, text)
            self.assertIsNone(link.check()[0])

    def test_failed_profile_selection_keeps_the_specific_reason(self):
        with linked() as (app, panel, br, ctrl, clock, held, writes, update):
            clock.advance(0.02)
            br.encoder_link.accept(en(br.encoder_link, round(clock()*1000), "F,F,F,F,B,1"))
            initial = list(writes)
            with patch.object(app, "log") as note:
                app.profile_buttons["fine"].invoke()
                self.assertEqual(note.call_count, 1)
                self.assertIn("ID 3", note.call_args.args[0])
            self.assertFalse(app.armed)
            self.assertEqual(app.var_profile.get(), "linked")
            self.assertEqual(app.speed_profile, "linked")
            self.assertEqual(initial, writes)
            update()
            self.assertEqual(app.speed_profile, "linked")
            self.assertFalse(app.armed)
            app.profile_buttons["fine"].invoke()
            self.assertEqual(app.speed_profile, "fine")

    def test_timing_hint_uses_only_a_fresh_stop_observation(self):
        from linked_unlock import ReversalHint
        def result(gap, hold, stop=None, stamp=None, mask=1):
            hint = ReversalHint(measured=True)
            hint.sample([650,130,130], 0)
            hint.sample([0,0,0], 1)
            on = 1 + gap
            hint.sample([-650,-130,-130], on)
            if stop is not None:
                hint.sample([-650,-130,-130], on+stop,
                            waiting=mask, received=on+(stop if stamp is None else stamp))
            hint.sample([0,0,0], on+hold)
            return hint.text(on+hold)
        self.assertIn("J/K/L", result(.075,.45))
        self.assertIn("0.2", result(.075,.45))
        self.assertIn("0.55", result(.075,.45))
        self.assertFalse(result(.2,.45))
        self.assertFalse(result(.175,.45))
        self.assertFalse(result(.075,.55))
        self.assertTrue(result(.075,.55,.28).startswith("J "))
        # Longest observed UI sampling interval was 37.23 ms. In flip55a
        # phase 2 was still seen 294 ms before the sampled release.
        self.assertTrue(result(.067,.557,.263).startswith("J "))
        self.assertFalse(result(.068,.536,.222))
        self.assertFalse(result(.075,.55,.28,stamp=-.02))
        self.assertFalse(result(.075,.55,.28,stamp=.4))
        self.assertFalse(result(.075,.55,.28,mask=2))
        self.assertIn("J/K/L", result(.24,.35))
        self.assertFalse(result(.4,.19))

    def test_measured_advice_only_at_qualified_en1_presets(self):
        for profile, sr, jh, expected in (
            ("linked", 1, 1, True), ("fine", 1, 1, True),
            ("linked", 0, 1, False), ("original", 1, 1, False),
            ("linked", 1, 2, False),
        ):
            with self.subTest(profile=profile,sr=sr,jh=jh), linked() as ctx:
                app, panel, br, ctrl, clock, held, writes, update = ctx
                app.profile_buttons[profile].invoke()
                update(sr=sr, jh=jh, zw=0, js=9)
                app._set_armed(True)
                self.assertEqual(app.reverse_hint.measured, expected)
                app._set_armed(False)
                self.assertFalse(app.reverse_hint.measured)
                self.assertFalse(app.reverse_hint.text(clock()))

class SupplyGateTest(unittest.TestCase):
    def begin(self, ctx, requested=450):
        app, panel, br, ctrl, clock, held, writes, update = ctx
        update(on=False, vp=1)
        app.toggle_arm()
        self.assertTrue(app.unlock.pending)
        self.assertIn("UNR3C\r", writes)
        self.assertFalse(any(f[0]==0xF3 for _, f in br.frames))
        self.assertFalse(app.armed)
        br.mechanism_readback=(clock()+.008,f"UNR,ok=1,valid=0,reg=60,raw=00000000,at={requested}")
        update(.03,on=False,vp=1,busy=1)
        update(.10,on=False,vp=1,busy=1)
        self.assertIn("UNR?\r", writes)

    def test_voltage_result_must_match_mcu_request_window_including_wrap(self):
        for start,at,allow in ((450,449,False),(450,550,False),(450,450,True),
                               (0xfffffff8,8,True),(0xfffffff8,100,False)):
            with self.subTest(start=start,at=at),linked("01",False) as ctx:
                app,panel,br,ctrl,clock,held,writes,update=ctx
                self.begin(ctx,start)
                br.mechanism_readback=(clock()+.008,f"UNR,ok=1,valid=1,reg=60,raw=41C00000,at={at}")
                for _ in range(3):update(.05,on=False,vp=1)
                self.assertEqual(any(f[0]==0xF3 for _,f in br.frames),allow)
                self.assertFalse(app.armed)

    def test_driver_reenable_checks_supply_even_if_all_axes_are_ready(self):
        with linked("07",False) as ctx:
            app,panel,br,ctrl,clock,held,writes,update=ctx
            self.begin(ctx)
            br.mechanism_readback=(clock()+.008,"UNR,ok=1,valid=1,reg=60,raw=419E1A80,at=451")
            update(.04,on=False,vp=1)
            self.assertFalse(app.armed or app.unlock.pending)
            self.assertFalse(any(f[0]==0xF3 for _,f in br.frames))
        with linked() as (app,panel,br,ctrl,clock,held,writes,update):
            update(vp=1)
            app.toggle_arm()
            self.assertTrue(app.armed)
            self.assertFalse(any(c.startswith("UNR") for c in writes))

    def test_float_boundaries_are_reported_without_hiding_a_trip(self):
        from linked_unlock import bus_voltage, supply_problem
        self.assertEqual(supply_problem(bus_voltage("41A00000")),"")
        self.assertEqual(supply_problem(bus_voltage("41E00000")),"")
        self.assertNotIn("20.000 V 低于",supply_problem(bus_voltage("419FFFFF")))
        self.assertNotIn("28.000 V 高于",supply_problem(bus_voltage("41E00001")))
        self.assertIn("21.000",supply_problem(20.8,20.0))
        for raw in ("7F800000","FFC00000","BF800000","00000000","41E0000X",None):
            self.assertIsNone(bus_voltage(raw))

    def test_cold_voltage_rejection_precedes_all_enables(self):
        for raw, valid, reg in (("XXXXXXXX",1,60),("7FC00000",1,60),
                                ("41F00000",1,60),("41C00000",0,60),
                                ("41C00000",1,10),("419E1A80",1,60)):
            with self.subTest(raw=raw,valid=valid,reg=reg), linked("01",False) as ctx:
                app, panel, br, ctrl, clock, held, writes, update = ctx
                self.begin(ctx)
                br.mechanism_readback=(clock()+.008,f"UNR,ok=1,valid={valid},reg={reg},raw={raw},at=465")
                for _ in range(6):
                    update(.05,on=False,vp=1)
                self.assertFalse(app.armed or app.unlock.pending)
                self.assertFalse(any(f[0]==0xF3 for _,f in br.frames))
                self.assertFalse(any(x.startswith(("UE","UQ0","UR","UB","UV")) for x in writes))
                if raw=="419E1A80":
                    self.assertIn("19.763",app.unlock.message)
                    self.assertIn("20.000",app.unlock.message)
                    self.assertIn("供电",app._banner()[0])
                update(.08,on=False,vp=1)
                self.assertFalse(app.unlock.pending or app.armed)

    def test_cold_voltage_waits_for_fresh_idle_before_enable(self):
        with linked("01",False) as ctx:
            app, panel, br, ctrl, clock, held, writes, update = ctx
            self.begin(ctx)
            br.mechanism_readback=(clock()+.008,"UNR,ok=1,valid=1,reg=60,raw=41C00000,at=465")
            update(.03,on=False,vp=1,busy=1)
            self.assertFalse(any(f[0]==0xF3 for _, f in br.frames))
            update(.09,on=False,vp=1)
            self.assertEqual(sum(f[0]==0xF3 for _, f in br.frames),4)
            update(.05,on=True,vp=1)
            self.assertIn("UE1\rU?\r",writes)
            self.assertFalse(app.armed)

    def test_old_missing_cancelled_or_changed_power_sample_cannot_enable(self):
        for stop in ("old","cancel","key","timeout","changed"):
            with self.subTest(stop=stop),linked("01",False) as ctx:
                app, panel, br, ctrl, clock, held, writes, update = ctx
                self.begin(ctx)
                if stop=="cancel":app.toggle_arm()
                if stop=="key":held.add(ord("K"))
                if stop!="timeout":
                    br.mechanism_readback=(clock()+(-.01 if stop=="old" else .01),
                                          "UNR,ok=1,valid=1,reg=60,raw=41C00000,at=465")
                for _ in range(13): update(.09,on=False,vp=int(stop!="changed"))
                self.assertFalse(app.armed or app.unlock.pending)
                self.assertFalse(any(f[0]==0xF3 for _,f in br.frames))
                self.assertNotIn("UR\r",writes)


class ControlTimerTest(unittest.TestCase):
    def test_timer_only_while_en1_armed_and_balanced_on_close(self):
        with patch("keyboard_drive._en1_timer_api") as load_api:
            api=load_api.return_value
            api.timeBeginPeriod.return_value=api.timeEndPeriod.return_value=0
            with linked() as (app, panel, br, ctrl, clock, held, writes, update):
                api.timeBeginPeriod.assert_not_called()
                app._set_armed(False)
                update(sr=1)
                app.toggle_arm()
                self.assertTrue(app.armed)
                app._set_armed(True)
                api.timeBeginPeriod.assert_called_once_with(2)
                app.emergency_stop()
                self.assertFalse(app.armed)
                api.timeEndPeriod.assert_called_once_with(2)
                app._set_armed(False)
                br.encoder_v1=False
                app._set_armed(True)
                app._set_armed(False)
                api.timeBeginPeriod.assert_called_once_with(2)
                api.timeEndPeriod.assert_called_once_with(2)
                br.encoder_v1=True
                app._set_armed(True)
            self.assertEqual(api.timeBeginPeriod.call_count,2)
            self.assertEqual(api.timeEndPeriod.call_count,2)

    def test_prior_firmware_keeps_its_original_control_timing(self):
        with patch("keyboard_drive._en1_timer_api") as load_api:
            with linked() as (app, panel, br, ctrl, clock, held, writes, update):
                app.toggle_arm()
                self.assertTrue(app.armed)
                app.toggle_arm()
            load_api.return_value.timeBeginPeriod.assert_not_called()

    def test_unavailable_timer_does_not_hold_up_stop(self):
        with patch("keyboard_drive._en1_timer_api") as load_api:
            api=load_api.return_value
            api.timeBeginPeriod.return_value=97
            with linked() as (app, panel, br, ctrl, clock, held, writes, update):
                update(sr=1)
                app.toggle_arm()
                self.assertTrue(app.armed)
                app.emergency_stop()
                self.assertFalse(app.armed)
            api.timeEndPeriod.assert_not_called()
            load_api.return_value=None
            with linked() as (app, panel, br, ctrl, clock, held, writes, update):
                update(sr=1)
                app.toggle_arm()
                self.assertTrue(app.armed)
                app.toggle_arm()
                self.assertFalse(app.armed)


class MainLinkedTest(unittest.TestCase):
    def test_armed_en1_keyboard_scan_keeps_existing_vector_and_lease_guards(self):
        with linked() as ctx:
            app, panel, bridge, _ctrl, clock, _held, writes, update = ctx
            # Inspect only the next schedule for this panel, excluding GUI timers.
            def next_scan():
                with patch.object(app.root, "after") as schedule:
                    panel.tick()
                return next(
                    c.args[0] for c in schedule.call_args_list
                    if len(c.args) > 1 and c.args[1] == panel.tick
                )

            with patch("mechanism_panel.time.monotonic", clock):
                update(0.10)
                self.assertEqual(next_scan(), 20)
                app.toggle_arm()
                self.assertTrue(app.armed and bridge.encoder_v1)
                self.assertEqual(next_scan(), 10)
                self.assertFalse(any(line.startswith("UV") for line in writes))
                app.toggle_arm()
                self.assertFalse(app.armed)
                self.assertEqual(next_scan(), 20)

    def test_straight_launch_requires_fresh_zero_and_starts_at_zero(self):
        for action, zeroes, expected in [
            ("forward", True, 5),
            ("back", True, 5),
            ("forward", False, 2),
            ("cw", True, 2),
        ]:
            with self.subTest(action=action, zeroes=zeroes), linked() as ctx:
                app, _panel, _br, ctrl, _clock, _held, _writes, update = ctx
                app.cfg.gears[1] = 30
                app.set_gear(1)
                app.cfg.rot_ratio = 1.0
                update(0.10)
                app.toggle_arm()
                self.assertTrue(app.armed)
                if not zeroes:
                    ctrl.motors[2].zero_pair = (None, None)
                app.active = {action}
                app._drive()
                self.assertFalse(any(app.speeds.values()))
                update(0.10)
                app._drive()
                self.assertEqual(list(map(abs, app.speeds.values())), [expected] * 4)
                app.active.clear()
                app._drive()
                self.assertFalse(any(app.sent.values()))

    def test_primed_trajectory_monotone_bounded_and_never_reuses_motion(self):
        import drive

        for speed in (20, 30, 40, 80, 120):
            for direction in (-1, 1):
                requested = dict.fromkeys(drive.WHEELS, speed * direction)
                planner = drive.WheelTrajectory()
                self.assertFalse(any(planner.update(requested, 0.0).values()))
                planner.prime_straight_start()
                previous = 0
                for i in range(1, 101):
                    q = planner.update(requested, i * 0.02)
                    self.assertTrue(
                        all(previous <= v * direction <= speed for v in q.values())
                    )
                    previous = q["LF"] * direction
                self.assertEqual(previous, speed)
                with self.assertRaises(ValueError):
                    planner.prime_straight_start()
                planner.reset(3.0)
                self.assertFalse(any(planner.update(requested, 3.0).values()))

    def test_no_panel_key_gate_session_release_both_and_lock(self):
        with linked() as (app, axes, br, _ctrl, _clock, held, writes, update):
            self.assertIsNone(axes.window)
            held.add(ord("K"))
            axes.tick()
            app.toggle_arm()
            self.assertFalse(app.armed)
            self.assertFalse(any(x.startswith(("UB", "UE", "UR")) for x in writes))
            held.clear()
            update()
            app.toggle_arm()
            self.assertTrue(app.armed)
            self.assertTrue(axes.keyboard_eligible())
            self.assertFalse(axes.keyboard_eligible(panel_only=True))
            held.update(map(ord, "JKL"))
            update()
            self.assertIn("UBH\r", writes)
            update(token=2, va=1, vd=1)
            self.assertEqual(axes.parallel.values, [650, 130, 130])
            self.assertTrue(writes[-1].startswith("UV00000002"))
            app.keys.actions = lambda: {"forward"}
            for _ in range(10):
                update(token=2, va=1, vd=1, seq=axes.parallel.sequence, vm="07")
                app.tick()
            self.assertTrue(any(app.speeds.values()))
            self.assertTrue(app.armed and axes.drive_compatible())
            held.discard(ord("K"))
            update(token=2, va=1, vd=1, seq=axes.parallel.sequence, vm="07")
            self.assertEqual(axes.parallel.values, [650, 0, 130])
            app.toggle_arm()
            self.assertFalse(app.armed or axes.parallel.busy())
            self.assertIn("US\r", writes)
            self.assertNotIn("UX\r", writes)
            self.assertEqual(
                {a for a, f in br.frames if f == x42s.FRAME_STOP}, {1, 2, 3, 4}
            )
            before = len(writes)
            update()
            self.assertFalse(any(x.startswith("UB") for x in writes[before:]))

    def test_one_enter_sequences_wheels_lift_extension(self):
        with linked("01", False) as (
            app,
            axes,
            br,
            _ctrl,
            _clock,
            _held,
            writes,
            update,
        ):
            app.toggle_arm()
            self.assertTrue(app.unlock.pending)
            self.assertFalse(app.armed)
            self.assertEqual(sum(f[0] == 0xF3 for _, f in br.frames), 4)
            for _ in range(10):
                update()
                if "UE1\rU?\r" in writes:
                    break
            self.assertIn("UE1\rU?\r", writes)
            update(busy=1)
            self.assertFalse(axes.preparation.active)
            update(mask="03")
            self.assertTrue(axes.preparation.active)
            self.assertEqual(writes.count("UE1\rU?\r"), 1)
            self.assertFalse(any(x.startswith(("UB", "UR", "UX")) for x in writes))
            self.assertFalse(app.armed or br.speed_frames())
            # Independent ID6 state-machine tests cover all prepare/readback phases.
            axes.preparation.active = False
            axes.preparation.phase = "done"
            update(mask="07")
            self.assertTrue(app.armed)
            self.assertFalse(app.unlock.pending)
            self.assertFalse(br.speed_frames())

    def test_pending_arm_is_cancellable_no_auto_resume(self):
        for mode in (
            "focus",
            "held",
            "base_key",
            "reject",
            "cancel",
            "stale",
            "stop",
            "fault",
        ):
            with (
                self.subTest(mode=mode),
                linked("03") as (app, axes, br, _ctrl, clock, held, writes, update),
            ):
                app.toggle_arm()
                self.assertTrue(app.unlock.pending)
                self.assertTrue(axes.preparation.active)
                if mode == "focus":
                    app.keys.focused = lambda: False
                if mode == "base_key":
                    app.keys.actions = lambda: {"forward"}
                if mode == "held":
                    held.add(ord("L"))
                if mode == "reject":
                    br.mechanism_rejection = (clock() + 0.01, status(ok=0))
                if mode == "cancel":
                    app.toggle_arm()
                if mode == "stop":
                    app.emergency_stop()
                if mode == "stale":
                    clock.advance(0.51)
                    axes.tick()
                else:
                    update(fault=int(mode == "fault"))
                self.assertFalse(
                    app.armed or app.unlock.pending or axes.preparation.active
                )
                held.clear()
                update(mask="07")
                self.assertFalse(app.armed or br.speed_frames())
                self.assertFalse(any(x.startswith(("UB", "UV", "UR")) for x in writes))

    def test_missing_link_capability_no_silent_downgrade(self):
        with linked() as (app, _axes, _br, _ctrl, _clock, _held, writes, update):
            update(mix=0, jh=0)
            app.toggle_arm()
            self.assertFalse(app.armed or app.unlock.pending)
            self.assertFalse(any(x.startswith(("UB", "UE")) for x in writes))

    def test_speed_profile_and_reconnect_never_alter_saved_settings(self):
        with linked() as (app, p, _br, _ctrl, _clock, held, _writes, update):
            app.cfg.gears = [120, 80, 120]
            self.assertEqual(app.speed_profile, "linked")
            self.assertEqual(app._gear_rpm(app.gear), 40)
            self.assertEqual([app._gear_rpm(i) for i in range(3)], [20, 30, 40])
            self.assertEqual(p.parallel.axis_efforts, (650, 130, 130))
            app.profile_buttons["fine"].invoke()
            self.assertEqual(app._gear_rpm(app.gear), 12)
            self.assertEqual(app._gear_rpm(app.gear, turn=True), 8)
            self.assertEqual(p.parallel.axis_efforts, (650, 130, 130))
            app.profile_buttons["original"].invoke()
            self.assertEqual(app._gear_rpm(app.gear), 80)
            self.assertEqual(p.parallel.axis_efforts, (3500, 150, 150))
            app.toggle_arm()
            app.var_profile.set("linked")
            app._change_speed_profile()
            self.assertEqual(app._gear_rpm(app.gear), 80)
            held.update(map(ord, "JKL"))
            update()
            update(token=1, va=1, vd=1)
            self.assertEqual(p.parallel.values, [3500, 150, 150])
            held.clear()
            app.toggle_arm()
            update()
            app._reset_speed_profile()
            self.assertEqual(app._gear_rpm(app.gear), 40)
            self.assertEqual(p.parallel.axis_efforts, (650, 130, 130))
            self.assertEqual(app.cfg.gears, [120, 80, 120])
            app.cfg.gears[2] = 23
            self.assertEqual(app._gear_rpm(2), 23)

    def test_profile_and_arm_guard_accept_only_neutral_controls(self):
        with linked() as (app, _p, _br, _ctrl, clock, held, writes, update):
            for key in (74, 75, 76, 32, 27):
                held.add(key)
                app.profile_buttons["original"].invoke()
                app.toggle_arm()
                self.assertEqual(app.speed_profile, "linked")
                self.assertEqual(app.var_profile.get(), "linked")
                self.assertFalse(app.armed)
                held.clear()
            for issue in ({"fault": 1}, {"busy": 1}):
                update(**issue)
                app.profile_buttons["original"].invoke()
                self.assertEqual(app.speed_profile, "linked")
            update()
            clock.advance(0.55)
            app.profile_buttons["original"].invoke()
            self.assertEqual(app.speed_profile, "linked")
            self.assertFalse(any(c.startswith(("UB", "UV", "UR")) for c in writes))

    def test_motion_focus_loss_and_explicit_emergency_have_distinct_stops(self):
        for cause in ("focus", "typing", "space", "escape", "stale", "feedback"):
            with (
                self.subTest(cause=cause),
                linked() as (app, p, br, _ctrl, clock, held, writes, update),
            ):
                app.toggle_arm()
                held.update(map(ord, "JKL"))
                update()
                app.keys.actions = lambda: {"forward"}
                for i in range(6):
                    update(token=2, va=1, vd=1, seq=p.parallel.sequence, vm="07")
                    app.tick()
                self.assertTrue(
                    p.parallel.busy() and any(app.sent.values()) and app.armed
                )
                if cause == "focus":
                    app.keys.focused = lambda: False
                if cause in ("space", "escape"):
                    held.add(32 if cause == "space" else 27)
                    p.check_keyboard(clock())
                if cause == "stale":
                    clock.advance(0.51)
                if cause == "feedback":
                    p.parallel.status["ready"] = 1
                    p.parallel.status["vm"] = 1
                with patch(
                    "keyboard_drive.typing_focus", return_value=cause == "typing"
                ):
                    app._drive()
                self.assertFalse(app.armed or p.parallel.busy())
                self.assertIn("US\r", writes)
                self.assertEqual("UX\r" in writes, cause not in ("focus", "typing"))
                self.assertEqual(
                    {i for i, f in br.frames if f == x42s.FRAME_STOP}, {1, 2, 3, 4}
                )
                app.keys.focused = lambda: True
                before = len(writes)
                for _ in range(3):
                    update()
                    app.tick()
                self.assertFalse(
                    app.armed or any(app.sent.values()) or p.parallel.busy()
                )
                self.assertFalse(
                    any(c.startswith(("UB", "UV", "UR")) for c in writes[before:])
                )

    def test_stop_proof_does_not_unlock_or_cancel_other_axes(self):
        with linked() as (app, p, _br, _ctrl, _clock, held, writes, update):
            app.toggle_arm()
            held.update(map(ord, "JKL"))
            update()
            update(token=3, va=1, vd=1)
            held.discard(ord("K"))
            update(mask="05", token=3, va=1, vd=1, seq=p.parallel.sequence, vm="07")
            held.update((ord("K"), 16))
            update(mask="05", token=3, va=1, vd=1, seq=p.parallel.sequence, vm="07")
            app._drive()
            self.assertTrue(app.armed and p.parallel.busy())
            self.assertEqual(p.parallel.values, [650, -130, 130])
            self.assertIn("等停", p.main_status())
            self.assertNotIn("US\r", writes)
            self.assertNotIn("UX\r", writes)
            update(mask="07", token=3, va=1, vd=1, seq=p.parallel.sequence, vm="07")
            self.assertNotIn("等停", p.main_status())
            self.assertTrue(app.armed)

    def test_ui_modes_cover_wasd_qe_with_simultaneous_vector_and_release(self):
        import drive

        for mode, caps, effort in (
            ("linked", (20, 30, 40), (650, 130, 130)),
            ("fine", (12, 12, 12), (650, 130, 130)),
            ("original", (120, 80, 120), (3500, 150, 150)),
        ):
            with (
                self.subTest(profile=mode),
                linked() as (app, p, _br, _ctrl, _clock, held, writes, update),
            ):
                app.cfg.gears = [120, 80, 120]
                app.cfg.max_rpm = 120
                app.cfg.rot_ratio = 1.0
                app.cfg.strafe_rpm = 80
                app.profile_buttons[mode].invoke()
                app.toggle_arm()
                held.update(map(ord, "JKL"))
                held.add(16)
                update()
                update(token=3, va=1, vd=1)
                expected = [-i for i in effort]
                self.assertEqual(p.parallel.values, expected)
                self.assertIn(
                    "UV000000030001" + "".join(f"-{v:04X}" for v in effort) + "\r",
                    writes,
                )
                app._redraw()
                self.assertEqual(
                    [
                        app.canvas.itemcget(item, "text")
                        for item in app.canvas.find_withtag("axis_key_label")
                    ],
                    ["J−", "K−", "L−"],
                )
                for i, limit in enumerate(caps):
                    app.set_gear(i)
                    for action in (
                        "forward",
                        "back",
                        "left",
                        "right",
                        "cw",
                        "ccw",
                        "forward+ccw",
                    ):
                        app.active = set(action.split("+"))
                        for tick in range(5):
                            update(
                                0.03,
                                token=3,
                                va=1,
                                vd=1,
                                seq=p.parallel.sequence,
                                vm="07",
                            )
                            app._drive()
                            self.assertTrue(app.armed)
                            self.assertEqual(p.parallel.values, expected)
                        req = app.requested_speeds
                        vx, vy, wz = drive.axes_from_actions(app.active)
                        cap = 8 if mode == "fine" and wz else limit
                        self.assertEqual(
                            req, drive.wheel_speeds(vx, vy, wz, cap, app.cfg)
                        )
                        self.assertLessEqual(
                            max(map(abs, app.sent.values())), max(caps)
                        )
                        self.assertTrue(any(app.sent.values()))
                        app.active.clear()
                        app._drive()
                        self.assertFalse(any(app.sent.values()))
                        self.assertTrue(p.parallel.busy())
                self.assertFalse(any(c.startswith(("UR", "UX")) for c in writes))

    def test_profile_selection_and_secondary_panel_show_same_efforts(self):
        with linked() as (app, p, _br, _ctrl, _clock, _held, _writes, _update):
            p.open()
            self.assertIn("0.065 rad/s", p.speed_text.get())
            self.assertIn("1.3 RPM", p.speed_text.get())
            app.profile_buttons["original"].invoke()
            self.assertIn("0.35 rad/s", p.speed_text.get())
            self.assertIn("1.5 RPM", p.speed_text.get())
            p.close()
            self.assertFalse(app.armed or p.parallel.busy())
            app._reset_speed_profile()
            self.assertEqual(p.parallel.axis_efforts, (650, 130, 130))
            self.assertEqual(app.gear, 2)

    def test_change_gear_when_cold_unlock_pending_cancels_and_does_not_move(self):
        with linked("03") as (app, p, _br, _ctrl, _clock, _held, writes, update):
            app.toggle_arm()
            self.assertTrue(app.unlock.pending)
            app.set_gear(0)
            self.assertFalse(app.armed or app.unlock.pending or p.preparation.active)
            update(mask="07")
            self.assertFalse(app.armed or any(app.sent.values()))
            self.assertFalse(any(c.startswith(("UB", "UV", "UR")) for c in writes))

    def test_offline_linked_viewer_seeks_and_cannot_enter_live_drive(self):
        from types import SimpleNamespace

        with linked() as (app, _panel, _br, _ctrl, clock, _held, writes, _update):
            p = app.track
            p.update(None, False)
            self.assertTrue(p.show_linked(overview=True))
            p.update(None, False)
            self.assertEqual(p.linked.cursor, p.linked.end)
            self.assertEqual(p.linked.name, "uiglgof40")
            for scene in ("uiglgob40", "uirev1", "uirev2", "uidense1", "uidense2", "fast4", "fast5", "uiglgof40"):
                p.buttons["全图"].invoke()
                p.update(None, False)
                self.assertEqual(p.linked.name, scene)
                p._seek(SimpleNamespace(x=p.WIDTH // 2))
                self.assertLessEqual(abs(p.linked.cursor - p.linked.end / 2), 1)
                p._pause(None)
                clock.advance(0.2)
                p.update(None, False)
                self.assertGreater(p.linked.cursor, p.linked.end / 2)
                self.assertFalse(p.trace.points)
            p.buttons["换轴"].invoke()
            p.update(None, False)
            self.assertEqual(p.linked.name, "fast5")
            p.buttons["联动"].invoke()
            p.update(None, False)
            self.assertEqual(p.linked.name, "fast5")
            self.assertEqual(p.linked.cursor, 0)
            p.demo()
            p.update(None, False)
            self.assertIsNone(p.linked)
            self.assertIsNotNone(p.playback)
            self.assertTrue(p.show_linked())
            p.update(None, False)
            self.assertIsNone(p.playback)
            self.assertNotIn("UV", "".join(writes))
            self.assertFalse(any(app.sent.values()))
            app.tick()
            self.assertIsNone(p.linked)
            self.assertFalse(p.show_linked())
            self.assertFalse(p.trace.points)
            self.assertFalse(app.armed)
            self.assertEqual(p.buttons["换轴"].cget("text"), "换轴")

    def test_reverse_hint_is_advisory_and_clears_after_lock(self):
        for duration, axes in ((0.36, "J/K/L"), (0.56, "J"), (0.76, "")):
            with self.subTest(duration=duration), linked() as ctx:
                app, p, _br, _ctrl, clock, held, writes, update = ctx
                app.toggle_arm()
                held.update(map(ord, "JKL"))
                update()

                def tick(update=update, p=p):
                    update(0.04, token=2, va=1, vd=1, seq=p.parallel.sequence, vm="07")

                tick()
                for _ in range(18):
                    tick()
                held.clear()
                tick()
                tick()
                held.update((16, 74, 75, 76))
                for _ in range(round(duration / 0.04)):
                    tick()
                self.assertEqual(p.parallel.values, [-650, -130, -130])
                held.clear()
                tick()
                notice = app.reverse_hint.text(clock())
                self.assertEqual(notice.split(" ", 1)[0], axes)
                if axes == "J":
                    self.assertIn("摆幅", notice)
                self.assertFalse(app.reverse_hint.text(clock() + 2.3))
                self.assertEqual(p.parallel.values, [0, 0, 0])
                self.assertTrue(app.armed)
                self.assertFalse(any(s.startswith(("US", "UX", "UR")) for s in writes))
                app.toggle_arm()
                self.assertFalse(app.reverse_hint.text(clock()))

    def test_active_input_gap_keeps_wheels_off_until_new_unlock(self):
        for worker_first in (True, False):
            with (
                self.subTest(worker=worker_first),
                linked() as (app, p, br, ctrl, clock, _held, writes, update),
            ):
                app.toggle_arm()
                app.keys.actions = lambda: {"back"}
                for _ in range(5):
                    update(0.025)
                    app.tick()
                self.assertTrue(app.armed and any(app.sent.values()))
                br.clear()
                # Reader + periodic worker remain healthy while the input loop
                # stalls. A fresh encoder packet cannot renew keyboard input.
                clock.advance(0.154)
                feed_healthy(ctrl)
                br.encoder_link.accept(en(br.encoder_link, round(1000 * clock())))
                if worker_first:
                    ctrl._refresh_locked(clock())
                    self.assertFalse(any(v for _, v in br.speed_frames()))
                app.tick()
                self.assertFalse(app.armed or any(app.sent.values()))
                self.assertEqual(
                    {i for i, f in br.frames if f == x42s.FRAME_STOP}, {1, 2, 3, 4}
                )
                self.assertFalse(any(v for _, v in br.speed_frames()))
                self.assertIn("US\r", writes)
                self.assertNotIn("UX\r", writes)
                for _ in range(5):
                    update(0.04)
                    app.tick()
                self.assertFalse(app.armed or p.parallel.busy())
                self.assertFalse(any(v for _, v in br.speed_frames()))
                app.keys.actions = lambda: set()
                app.toggle_arm()
                self.assertTrue(app.armed)

    def test_retained_canvas_does_not_duplicate_or_leak_stale_motion(self):
        with linked() as (app, _p, _br, _ctrl, clock, _held, _writes, _update):
            app.toggle_arm()
            app.active = {"forward"}
            app._redraw()
            ids = app.canvas.find_all()
            app._redraw()
            self.assertEqual(app.canvas.find_all(), ids)
            rows = (
                ("LF", 2, False, ((clock() - 0.105, 16, 12), (clock(), 18, 16)), 0),
            )
            app.track.manual(rows, "轮速", True)
            chart = app.track.plot.find_all()
            clock.advance(0.03)
            rows = (
                ("LF", 2, False, ((clock() - 0.105, 16, 12), (clock(), 19, 18)), 0),
            )
            app.track.manual(rows, "轮速", True)
            self.assertEqual(chart, app.track.plot.find_all())
            self.assertTrue(
                any(
                    app.track.plot.itemcget(i, "text") == "+18"
                    for i in chart
                    if app.track.plot.type(i) == "text"
                )
            )
            self.assertFalse(
                any(
                    app.track.plot.itemcget(i, "text") == "+16"
                    for i in chart
                    if app.track.plot.type(i) == "text"
                )
            )
            app.toggle_arm()
            app.active = set()
            app._redraw()
            self.assertFalse(
                any(app.canvas.type(i) == "line" for i in app.canvas.find_all())
            )
            app.track.update(None, False)
            self.assertTrue(app.track.show_linked(overview=True))
            app.track.update(None, False)
            app.track.manual((), "等待反馈", False)
            self.assertIsNone(app.track.linked)
            self.assertFalse(
                any(app.track.plot.type(i) == "text" for i in app.track.plot.find_all())
            )


if __name__ == "__main__":
    unittest.main()
