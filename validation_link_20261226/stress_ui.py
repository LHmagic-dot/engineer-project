"""Live Tk timers, fake keyboard, mock serial bridge and feedback. No hardware."""

import json
import sys
import time
import tkinter as tk
from pathlib import Path
from statistics import median
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "pc_remote"), str(HERE.parent / "tests_offline")]
import itertools

import keyboard_drive as kd
import x42s
from encoder_link import EncoderLink
from test_encoder_manual import en
from test_keyboard_drive import feed_wheel, make_ctrl
from test_parallel_client import status


def metrics(sample):
    return {
        "n": len(sample),
        "median": round(median(sample), 2),
        "p95": round(sorted(sample)[int(len(sample) * 0.95)], 2),
        "maximum": round(max(sample), 2),
    }


def run(seconds=60.0):
    errors = []

    def deny(*a, **kw):
        raise AssertionError("no hardware during offline test")

    with (
        patch("serial.Serial", deny),
        patch.object(x42s, "list_ports", return_value=[]),
    ):
        root = tk.Tk()
        root.withdraw()
        root.report_callback_exception = lambda cls, exc, tb: (
            errors.append(str(exc)),
            root.quit(),
        )
        app = kd.App(root)
        app.keys.focused = lambda: True
        app.keys.win = False
        app.cfg.gears = [120, 80, 120]
        app.cfg.max_rpm = 120
        app.cfg.acc = 10
        app.cfg.rot_ratio = 1
        app.cfg.strafe_rpm = 80
        br, ctrl = make_ctrl(loop=True)
        br.encoder_v1 = True
        br.ops_v2 = False
        br.encoder_link = EncoderLink()
        br.errors = 0
        app.bridge = br
        app.ctrl = ctrl
        root.focus_displayof = lambda: app.canvas
        app._reset_speed_profile()
        panel = app.mechanisms
        panel.foreground = lambda w: True
        keys = set()
        actions = set()
        panel.key_down = lambda key: key in keys
        app.keys.actions = actions.copy
        token = seq = vm = armed = 0
        vectors = []
        messages = []
        actual = app._drive
        ticks = []
        render = []

        def capture():
            ticks.append(time.monotonic())
            actual()

        app._drive = capture
        redraw = app._redraw

        def show():
            start = time.monotonic()
            redraw()
            render.append(1000 * (time.monotonic() - start))

        app._redraw = show

        def send(text):
            nonlocal token, seq, vm, armed
            for cmd in filter(None, text.split("\r")):
                messages.append(cmd)
                if cmd == "UBH":
                    token += 1
                    armed = 1
                    seq = 0
                elif cmd.startswith("UV"):
                    if int(cmd[2:10], 16) != token:
                        raise AssertionError("session")
                    seq = int(cmd[10:14], 16)
                    vals = [int(cmd[i : i + 5], 16) for i in (14, 19, 24)]
                    if any(abs(a) > b for a, b in zip(vals, (650, 130, 130))):
                        raise AssertionError("preset")
                    vectors.append(vals)
                    vm = sum(1 << i for i, x in enumerate(vals) if x)
                    br.mechanism_ack = (time.monotonic(), f"UK,V,{token:08X},{seq:04X}")
                elif cmd == "US":
                    vm = armed = 0
                elif cmd != "U?":
                    raise AssertionError(cmd)

        br._write = send
        start = time.monotonic()
        last = last_wheel = start - 0.15
        pos = [0.0] * 4
        began = None

        def source():
            nonlocal last, last_wheel, began
            now = time.monotonic()
            if now - last > 0.029:
                last = now
                br.encoder_link.accept(en(br.encoder_link, int(now * 1000)))
                br.mechanism_status = (
                    now,
                    status(
                        token,
                        armed,
                        seq,
                        ready="07",
                        vd=armed,
                        vm=f"{vm:02X}",
                        uack=1,
                        xhost=1,
                        mix=1,
                        jh=1,
                        ymax=5000,
                    ),
                )
            if now - last_wheel > 0.085:
                for i in range(4):
                    rpm = ctrl.motors[i + 1].target_rpm
                    pos[i] += rpm * (now - last_wheel) * 65536 / 60
                    feed_wheel(ctrl, i + 1, rpm=rpm, position=round(pos[i]))
                last_wheel = now
            if began is None and now - start > 0.6:
                app.toggle_arm()
                if not app.armed:
                    raise AssertionError("mock unlock refused")
                began = now
                ticks.clear()
            if began is not None:
                if not app.armed:
                    raise AssertionError("unexpected lock or expiry")
                t = now - began
                actions.clear()
                keys.clear()
                if t < seconds:
                    sign = int(t / 0.42) % 2
                    if t % 0.42 < 0.35:
                        keys.update(map(ord, "JKL"))
                        if sign:
                            keys.add(16)
                        if int(t / 0.42) % 7 == 3:
                            keys.remove(ord("K"))
                    if t % 1.3 < 1.08:
                        actions.add(
                            ("forward", "back", "left", "right", "cw", "ccw")[
                                int(t / 1.3) % 6
                            ]
                        )
                    gear = int(t / 2.6) % 3
                    if app.gear != gear:
                        app.set_gear(gear)
                elif t > seconds + 0.6:
                    if any(app.sent.values()) or any(panel.parallel.values):
                        raise AssertionError("stale motion on release")
                    app.toggle_arm()
                    if app.armed or panel.parallel.busy():
                        raise AssertionError("unlock persisted")
                    root.quit()
                    return
            root.after(6, source)

        try:
            root.after(0, source)
            root.after(
                int((seconds + 6) * 1000),
                lambda: (errors.append("timeout"), root.quit()),
            )
            root.mainloop()
            if errors:
                raise AssertionError(errors)
            if max(abs(v) for i, v in br.speed_frames()) > 40:
                raise AssertionError("wheel limit")
            if any(c.startswith(("UX", "UR")) for c in messages):
                raise AssertionError("unexpected stop/reset")
            turns = []
            for i in range(3):
                signs = [v[i] for v in vectors if v[i]]
                turns.append(sum(s * t < 0 for s, t in itertools.pairwise(signs)))
            if min(turns) < int(seconds / 1.4):
                raise AssertionError("missed vector")
            return {
                "offline": True,
                "seconds": seconds,
                "turns_requested": turns,
                "uv": len(vectors),
                "F6": len(br.speed_frames()),
                "tick_ms": metrics(
                    [(b - a) * 1000 for a, b in itertools.pairwise(ticks)]
                ),
                "left_canvas_ms": metrics(render),
                "held_after_stop": False,
            }
        finally:
            ctrl.close()
            root.destroy()


if __name__ == "__main__":
    print(json.dumps(run(float(sys.argv[1]) if len(sys.argv) > 1 else 60.0)))
