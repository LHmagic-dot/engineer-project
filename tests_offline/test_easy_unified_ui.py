"""Offline unit tests for unified --easy control UI mode in keyboard_drive.py."""
from __future__ import annotations

import contextlib
from pathlib import Path
import sys
import threading
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "pc_remote", ROOT / "tests_offline"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import keyboard_drive as kd  # noqa: E402
import x42s  # noqa: E402
from encoder_link import EncoderLink  # noqa: E402
from test_encoder_manual import en  # noqa: E402
from test_keyboard_drive import FakeClock, feed_healthy, gui_app, make_ctrl  # noqa: E402


class TestEasyUnifiedUI(unittest.TestCase):
    def test_optional_ops50_never_binds_lg_and_polls_op1(self) -> None:
        b = x42s.SlcanBridge.__new__(x42s.SlcanBridge)
        b.errors = 0
        b._wlock = threading.Lock()
        b.ser = Mock()
        b.ser.write.side_effect = len
        b._recorder = b.axis_watch = b.can2_health = None
        calls = []

        def cmd(s, *args, **kwargs):
            calls.append(s)
            return {
                "V": "V1013",
                "L?": "LENC1G",
                "L3": "LENC1OPS50",
                "UL?": "UL,ok=1,id=0,run=0,why=0,total=0,event=0,tx=0,rx=0,esr=00000000,at=100,9D28",
                "C": "",
                "S6": "",
                "O": "",
            }[s]

        b._command = cmd
        b.probe_lift_trace = lambda: None
        b.open_channel(require_drive=True, optional_ops50=True)
        self.assertNotIn("LG", calls)
        self.assertFalse(b.ops50)
        self.assertTrue(b.ops_supported)
        self.assertTrue(b._optional_ops50)

        written = []
        b._write = lambda text, **kw: written.append(text)
        b.poll_ops()
        self.assertTrue(any(w.startswith("PE") for w in written))
        self.assertIn("P?\r", written)

    @contextlib.contextmanager
    def easy_app(self, *, chassis_only: bool = False):
        clock = FakeClock()
        with (
            patch("serial.Serial", side_effect=AssertionError("no hardware")),
            patch.object(x42s, "list_ports", return_value=[]),
            gui_app(clock) as a,
            patch.object(a.root, "focus_displayof", return_value=a.canvas),
        ):
            a.easy = True
            a.easy_chassis_only = chassis_only
            b, c = make_ctrl()
            b.encoder_v1 = True
            b.ops50 = False
            b.ops_v2 = False
            b.ops_supported = True
            b._optional_ops50 = True
            b.errors = 0
            b.encoder_link = EncoderLink()
            b._write = Mock()
            a.bridge, a.ctrl = b, c
            a.mechanisms.key_down = lambda vk: False
            a._reset_speed_profile()
            for _ in range(5):
                clock.advance(0.08)
                feed_healthy(c)
                b.encoder_link.accept(en(b.encoder_link, round(clock() * 1000)))
            yield a, b, c, clock

    def test_easy_chassis_only_unlocks_without_can2_commands(self) -> None:
        with self.easy_app(chassis_only=True) as (a, b, c, _clock):
            self.assertEqual(a.speed_profile, "original")
            a.toggle_arm()
            self.assertTrue(a.armed, list(a._log_queue))
            # No CAN2 U* commands sent in chassis-only mode.
            for call in b._write.call_args_list:
                self.assertFalse(str(call.args[0]).startswith("U"))

    def test_easy_focus_loss_holds_zero_without_disarming_and_space_stops(self) -> None:
        with self.easy_app(chassis_only=True) as (a, b, c, clock):
            a.toggle_arm()
            self.assertTrue(a.armed)
            a.active = {"forward"}
            for i in range(8):
                clock.advance(0.02)
                if i % 3 == 0:
                    feed_healthy(c)
                b.encoder_link.accept(en(b.encoder_link, round(clock() * 1000)))
                a._drive(clock())
            self.assertTrue(any(v != 0 for v in a.speeds.values()), list(a._log_queue))

            # Window loses focus: smoothly hold 0 RPM while remaining armed!
            a.keys.focused = lambda: False
            clock.advance(0.02)
            a._drive(clock())
            self.assertTrue(a.armed)
            self.assertTrue(all(v == 0 for v in a.speeds.values()))

            # Explicit emergency_stop (Space / Esc) immediately disarms and sends FRAME_STOP.
            a.emergency_stop("手动急停")
            self.assertFalse(a.armed)
            self.assertEqual({i for i, d in b.frames if d == x42s.FRAME_STOP}, {1, 2, 3, 4})


if __name__ == "__main__":
    unittest.main()
