"""Host-only UART scheduling and reply codec tests."""

import unittest
from types import SimpleNamespace
from linked_uart_bench import SerialLane, edge_metrics, wheel_reply
import x42s
from mechanism_client import parse_status
from test_linked_main import linked
from test_keyboard_drive import feed_wheel
from test_parallel_client import status


class LostReceipt(unittest.TestCase):
    def start(self, ctx, sr=1):
        app, panel, _bridge, _ctrl, clock, held, writes, update = ctx
        update(0.10, sr=sr)
        app.toggle_arm()
        held.update(map(ord, "JKL"))
        update(0.01, sr=sr)
        self.assertEqual(writes[-1], "UBH\r")
        panel.last_query = clock()
        update(0.02, token=2, va=1, vd=1, sr=sr)
        self.assertTrue(writes[-1].startswith("UV000000020001"))
        self.assertTrue(panel.parallel.in_flight)
        writes.clear()

    def test_one_early_query_keeps_original_deadline_and_waits_for_a_proof(self):
        with linked() as ctx:
            app, panel, br, _ctrl, clock, held, writes, update = ctx
            self.start(ctx)
            receipts = []
            app._record_event = lambda k, p: (
                receipts.append(p) if k == "axis_receipt" else None
            )
            sent_at = panel.parallel.last_send
            clock.advance(0.039)
            panel.tick()
            self.assertEqual(writes, [])
            clock.advance(0.013)
            panel.tick()
            self.assertEqual(writes, ["U?\r"])
            self.assertEqual(sent_at, panel.parallel.last_send)
            held.discard(ord("J"))
            clock.advance(0.01)
            panel.tick()
            self.assertEqual(writes[-1], "USM0000000200011E\r")
            update(0.011, token=2, va=1, vd=1, vm="07", seq=0, sr=1)
            self.assertTrue(panel.parallel.in_flight)
            self.assertEqual(writes.count("U?\r"), 1)
            self.assertFalse(any(s.startswith("UV") for s in writes))
            update(0.015, token=2, va=1, vd=1, vm="07", seq=1, sr=1)
            self.assertEqual(writes[-1], "UV000000020002+0000+0082+0082\r")
            self.assertEqual([e["event"] for e in receipts], ["query", "status"])
            self.assertEqual([e["seq"] for e in receipts], [1, 1])
            self.assertAlmostEqual(receipts[-1]["wait_ms"], 88)
            self.assertTrue(app.armed)
            # A second delay must not turn into a storm of queries.
            update(0.055, token=2, va=1, vd=1, vm="07", seq=1, sr=1)
            self.assertEqual(writes.count("U?\r"), 1)
            self.assertTrue(panel.parallel.in_flight)

    def test_delayed_compact_then_isolated_loss_can_still_request_proof(self):
        with linked() as ctx:
            app, panel, br, _, clock, _, writes, update = ctx
            self.start(ctx)
            clock.advance(0.051)
            panel.tick()
            self.assertEqual(writes, ["U?\r"])
            clock.advance(0.014)
            br.mechanism_ack = (clock(), "UK,V,00000002,0001")
            panel.tick()
            self.assertTrue(writes[-1].startswith("UV000000020002"))
            # The last query was earlier than the lost vector; it can
            # acknowledge only the first one.
            update(0.024, token=2, va=1, vd=1, seq=1, vm="07", sr=1)
            clock.advance(0.029)
            panel.tick()
            self.assertTrue(panel.parallel.in_flight)
            self.assertEqual(writes.count("U?\r"), 2)
            update(0.031, token=2, va=1, vd=1, seq=2, vm="07", sr=1)
            self.assertTrue(writes[-1].startswith("UV000000020003"))
            clock.advance(0.055)
            panel.tick()
            self.assertEqual(writes.count("U?\r"), 2)
            self.assertTrue(app.armed)

    def test_late_proof_or_wrong_session_cannot_authorize_any_vector(self):
        for mode in ("none", "late", "wrong", "fault"):
            with self.subTest(mode=mode), linked() as ctx:
                _app, panel, _br, _ctrl, clock, _held, writes, update = ctx
                self.start(ctx)
                clock.advance(0.055)
                panel.tick()
                self.assertEqual(writes, ["U?\r"])
                if mode == "none":
                    clock.advance(0.067)
                    panel.tick()
                else:
                    update(
                        0.067 if mode == "late" else 0.015,
                        token=3 if mode == "wrong" else 2,
                        va=1,
                        vd=1,
                        vm="07",
                        seq=1,
                        sr=1,
                        fault=int(mode == "fault"),
                    )
                self.assertFalse(panel.parallel.busy())
                self.assertIn("US\r", writes)
                self.assertFalse(any(s.startswith(("UB", "UV", "UR")) for s in writes))

    def test_two_cached_replies_in_one_scan_obey_arrival_order_and_faults(self):
        for early, fault, ok in (
            ("compact", 0, True),
            ("full", 0, True),
            ("compact", 1, False),
            ("none", 0, False),
        ):
            with self.subTest(early=early, fault=fault), linked() as ctx:
                app, panel, br, _ctrl, clock, _held, writes, _update = ctx
                self.start(ctx)
                sent_at = panel.parallel.last_send
                clock.advance(0.080)
                panel.tick()
                clock.advance(0.045)
                br.mechanism_ack = (
                    sent_at + (0.105 if early == "compact" else 0.124),
                    "UK,V,00000002,0001",
                )
                br.mechanism_status = (
                    sent_at + (0.106 if early == "full" else 0.123),
                    status(
                        2,
                        1,
                        1,
                        mix=1,
                        vd=1,
                        vm="07",
                        jh=1,
                        xhost=1,
                        uack=1,
                        sr=1,
                        ymax=5000,
                        fault=fault,
                    ),
                )
                panel.tick()
                self.assertEqual(app.armed, ok)
                self.assertEqual(
                    any(s.startswith("UV000000020002") for s in writes), ok
                )
                if not ok:
                    self.assertIn("US\r", writes)

    def test_receipt_timeout_stops_all_four_wheels_in_same_scan(self):
        for via in ("scan", "full", "compact"):
            with self.subTest(via=via), linked() as ctx:
                app, panel, br, ctrl, clock, held, writes, update = ctx
                self.start(ctx)
                app.active = {"forward"}
                events = []
                app._record_event = lambda k, p, events=events: events.append((k, p))
                for _ in range(5):
                    clock.advance(0.02)
                    panel.tick()
                    app._drive(clock())
                self.assertTrue(app.armed and any(app.sent.values()))
                br.clear()
                clock.advance(0.021)
                if via == "compact":
                    br.mechanism_ack = (clock(), "UK,V,00000002,0001")
                elif via == "full":
                    br.mechanism_status = (
                        clock(),
                        status(
                            2,
                            1,
                            1,
                            mix=1,
                            vd=1,
                            vm="07",
                            jh=1,
                            xhost=1,
                            uack=1,
                            sr=1,
                            ymax=5000,
                        ),
                    )
                panel.tick()
                self.assertFalse(app.armed or panel.parallel.busy())
                self.assertFalse(any(app.sent.values()))
                self.assertEqual(
                    {i for i, f in br.frames if f == x42s.FRAME_STOP}, {1, 2, 3, 4}
                )
                self.assertTrue(
                    any("三轴指令确认超时" in p.get("reason", "") for _, p in events)
                )
                self.assertEqual(
                    [p["event"] for k, p in events if k == "axis_receipt"],
                    ["query", "timeout"],
                )
                self.assertIn("US\r", writes)
                writes.clear()
                update(0.02, token=2, sr=1)
                app._drive(clock())
                self.assertFalse(app.armed)
                self.assertFalse(any(s.startswith(("UB", "UV", "UR")) for s in writes))

    def test_no_extra_query_for_legacy_or_already_queried_frames(self):
        for older in (True, False):
            with self.subTest(older=older), linked() as ctx:
                _app, panel, _br, _ctrl, clock, _held, writes, _update = ctx
                self.start(ctx, sr=0 if older else 1)
                if not older:
                    panel.last_query = clock()
                clock.advance(0.052)
                panel.tick()
                self.assertEqual(writes, [])
                self.assertTrue(panel.parallel.in_flight)

    def test_full_status_at_sequence_wrap_requires_explicit_fixed_width_identity(self):
        wire = status(2, 1, 0, vd=1, sr=1, mix=1, uack=1, jh=1)
        self.assertEqual(parse_status(wire)["vs"], 0)
        for bad in (
            wire.replace(",vs=0000", ""),
            wire.replace("vs=0000", "vs=0"),
            wire.replace("vs=0000", "vs=+000"),
            wire.replace("token=00000002", "token=2"),
            wire.replace("vd=1", "vd=01").replace(",vs=0000", ""),
        ):
            self.assertIsNone(parse_status(bad))


class WheelProofs(unittest.TestCase):
    def begin(self, ctx, *, armed=True, sr=1):
        app, _, br, ctrl, clock, _, _, update = ctx
        update(0.1, sr=sr)
        if armed:
            app.toggle_arm()
            self.assertTrue(app.armed)
        br.clear()
        ctrl._poll_feedback(10, clock())
        self.samples = [(a, 0x35) for a in ctrl.motors]
        self.positions = [(a, 0x36) for a in ctrl.motors]
        self.statuses = [(a, 0x3C) for a in ctrl.motors]
        self.expect(br, self.samples + self.positions + self.statuses)

    def expect(self, br, expected):
        self.assertEqual(
            br.frames, [(mid, x42s.frame_read(code)) for mid, code in expected]
        )
        br.clear()

    def test_one_missing_position_requests_a_complete_batch_and_only_missing_status(
        self,
    ):
        with linked() as ctx:
            app, _, br, ctrl, clock, *_ = ctx
            receipts = []
            br._record = lambda kind, data: receipts.append((kind, data))
            self.begin(ctx)
            clock.advance(0.025)
            for addr in (1, 2, 4):
                feed_wheel(ctrl, addr)
            before = ctrl.motors[3].position_at, ctrl.motors[3].status_at
            for frame in ("36026B", "3C026B", "36000000000000", "3C030100"):
                ctrl._on_frame(3 << 8, bytes.fromhex(frame))
            clock.advance(0.075)
            ctrl._poll_feedback(11, clock())
            self.expect(br, self.samples + self.positions + [(3, 0x3C)])
            self.assertEqual(
                before, (ctrl.motors[3].position_at, ctrl.motors[3].status_at)
            )
            clock.advance(0.1)
            ctrl._poll_feedback(12, clock())
            self.expect(br, self.samples + self.positions)
            clock.advance(0.02)
            for addr in ctrl.motors:
                feed_wheel(ctrl, addr)
            clock.advance(0.08)
            ctrl._poll_feedback(13, clock())
            self.expect(br, self.samples)
            self.assertTrue(app.armed)
            self.assertEqual(receipts, [("wheel_recheck",
                {"position_missing": [3], "status_missing": [3], "interval_ms": 100})])

    def test_valid_position_and_stall_status_are_never_replaced_by_a_retry(self):
        with linked() as ctx:
            app, _, br, ctrl, clock, *_ = ctx
            self.begin(ctx)
            clock.advance(0.022)
            for addr in ctrl.motors:
                feed_wheel(ctrl, addr, status_m=5 if addr == 3 else 1)
            clock.advance(0.078)
            ctrl._poll_feedback(11, clock())
            self.expect(br, self.samples)
            self.assertTrue(ctrl.drive_issue())
            app._drive(clock())
            self.assertFalse(app.armed)

    def test_missing_status_alone_does_not_repeat_other_groups(self):
        with linked() as ctx:
            _, _, br, ctrl, clock, *_ = ctx
            self.begin(ctx)
            clock.advance(0.018)
            for addr in ctrl.motors:
                if addr in (1, 3):
                    ctrl._on_frame(addr << 8, bytes.fromhex("3600000000016B"))
                else:
                    feed_wheel(ctrl, addr)
            clock.advance(0.082)
            ctrl._poll_feedback(11, clock())
            self.expect(br, self.samples + [(3, 0x3C), (1, 0x3C)])

    def test_no_retry_outside_current_en1_session_or_the_following_cycle(self):
        for case in ("locked", "legacy", "op2", "lock", "restart", "late", "skipped"):
            with self.subTest(case=case), linked() as ctx:
                app, _, br, ctrl, clock, *_ = ctx
                self.begin(ctx, armed=case != "locked", sr=int(case != "legacy"))
                if case == "op2":
                    br.ops_v2 = True
                if case in ("lock", "restart"):
                    app._set_armed(False)
                    if case == "restart":
                        app._set_armed(True)
                br.clear()
                clock.advance(0.18 if case == "late" else 0.10)
                ctrl._poll_feedback(13 if case == "skipped" else 11, clock())
                self.expect(br, self.samples)


class WireTiming(unittest.TestCase):
    def test_full_duplex_and_queued_burst(self):
        tx, rx = SerialLane(), SerialLane()
        # 115200 bit/s, 8N1. A 1152 byte burst consumes precisely 100 ms.
        self.assertAlmostEqual(tx.put(3.0, 1152), 3.10)
        self.assertAlmostEqual(tx.put(3.02, 1152), 3.20)
        self.assertAlmostEqual(rx.put(3.02, 1152), 3.12)
        self.assertAlmostEqual(tx.put(3.4, 1152), 3.5)
        self.assertAlmostEqual(tx.queued, 0.08)
        self.assertEqual(tx.total, 3456)

    def test_key_to_controller_time_pairs_each_stroke_once(self):
        changes = [[1, 7], [121, 6], [150, 0]]
        events = [
            [9, "UV000000010001+028A+0082+0082"],
            [124, "USM0000000100011E"],
            [155, "UV000000010002+0000+0000+0000"],
        ]
        data = edge_metrics(changes, events)
        self.assertEqual(data["j"]["up"]["median"], 3)
        self.assertEqual(data["k"]["up"]["median"], 5)
        self.assertEqual(data["l"]["down"]["median"], 8)
        with self.assertRaises(AssertionError):
            edge_metrics([[1, 7], [155, 0]], events)
        with self.assertRaises(AssertionError):
            edge_metrics(changes, events[:-1])
        with self.assertRaises(AssertionError):
            edge_metrics([[1, 7], [2, 0], [51, 7], [150, 0]], events)

    def test_synthetic_driver_replies_match_actual_decoders(self):
        row = SimpleNamespace(w2=-40, p2=-123456)
        self.assertEqual(wheel_reply(2, 0x35, row), "T000002005350100286B")
        self.assertEqual(wheel_reply(2, 0x36, row), "T00000200736010001E2406B")
        self.assertEqual(wheel_reply(2, 0x3C, row), "T0000020043C03016B")
        self.assertEqual(wheel_reply(2, 0xFE, row), "T000002003FE026B")
        with self.assertRaises(ValueError):
            wheel_reply(2, 0xAA, row)


if __name__ == "__main__":
    unittest.main()
