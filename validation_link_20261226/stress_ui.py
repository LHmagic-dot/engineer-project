"""Live Tk timers, fake keyboard, mock serial bridge and feedback. No hardware."""

import json
import sys
import threading
import time
import tkinter as tk
from pathlib import Path
from statistics import median
from types import SimpleNamespace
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


def run(seconds=60.0, recorder=None, plant=None):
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
        def read_key(key):
            if plant is not None and key == ord("J") and app.armed:
                plant.scans.append(time.monotonic())
            return key in keys

        panel.key_down = read_key
        app.keys.actions = actions.copy
        token = seq = vm = armed = 0
        vectors = []
        vector_live = []
        vector_gaps = []
        last_vector = None
        messages = []
        actual = app._drive
        ticks = []
        render = []

        def capture(sampled_at=None):
            ticks.append(time.monotonic())
            actual(sampled_at)
            if plant is not None and plant.uneven:
                plant.track_sync(app)

        app._drive = capture
        redraw = app._redraw

        def show():
            start = time.monotonic()
            redraw()
            render.append(1000 * (time.monotonic() - start))

        app._redraw = show

        def send(text):
            nonlocal token, seq, vm, armed, last_vector
            for cmd in filter(None, text.split("\r")):
                messages.append(cmd)
                if cmd == "UBH":
                    token += 1
                    last_vector = None
                    armed = 1
                    seq = 0
                elif cmd.startswith("UV"):
                    if not armed or int(cmd[2:10], 16) != token:
                        raise AssertionError("session")
                    if int(cmd[10:14], 16) != (seq + 1) & 0xFFFF:
                        raise AssertionError("sequence")
                    seq = int(cmd[10:14], 16)
                    now = time.monotonic()
                    if last_vector is not None:
                        vector_gaps.append(1000 * (now - last_vector))
                    last_vector = now
                    vals = [int(cmd[i : i + 5], 16) for i in (14, 19, 24)]
                    if any(abs(a) > b for a, b in zip(vals, (650, 130, 130))):
                        raise AssertionError("preset")
                    if any(
                        bool(val) != (ord(key) in keys) for val, key in zip(vals, "JKL")
                    ):
                        raise AssertionError(("stale vector", vals, keys))
                    vectors.append(vals)
                    if all(vals) and all(app.sent.values()):
                        vector_live.append(vals)
                    vm = sum(1 << i for i, x in enumerate(vals) if x)
                    if plant is None:
                        br.mechanism_ack = (
                            time.monotonic(),
                            f"UK,V,{token:08X},{seq:04X}",
                        )
                elif cmd.startswith("USM"):
                    mask = int(cmd[15], 16)
                    if (plant is None or not armed or len(cmd) != 17 or not 1 <= mask <= 7
                            or int(cmd[3:11], 16) != token or int(cmd[11:15], 16) != seq
                            or mask ^ int(cmd[16], 16) != 15
                            or any(mask & (1 << i) and ord(key) in keys
                                   for i,key in enumerate("JKL"))):
                        raise AssertionError(("invalid release", cmd, keys))
                elif cmd == "US":
                    vm = armed = 0
                elif cmd != "U?":
                    current = panel.parallel
                    raise AssertionError((cmd, "last vector", current.sequence,
                        "pending ms", round(1000*(time.monotonic()-current.last_send)),
                        "poll ms",round(1000*(time.monotonic()-panel.last_query)),
                        "queries", getattr(panel,"_early_queries",None),
                        "missing",getattr(plant,"missing",None)))

        # Keep the same lock, serialization and last-moment guards as the live
        # bridge. Only the wire and incoming telemetry are simulated.
        record_frame = br.send
        blocked = []

        def sink(data):
            line = data.decode("ascii")
            if plant is not None:
                plant.send(line)
            if line.startswith("T"):
                frame = bytes.fromhex(line[10:-1])
                if len(frame) != int(line[9]):
                    raise AssertionError("DLC")
                record_frame(int(line[1:9], 16), frame)
            else:
                if not line.startswith("PE"):
                    send(line)
            return len(data)

        br.ser = SimpleNamespace(write=sink)
        br._wlock = threading.Lock()
        app.recorder = recorder

        def capture_event(name, data):
            if name == "tx_blocked":
                blocked.append(data)
            if recorder is not None:
                recorder.record(name, data)

        br._record = capture_event
        for method in ("_write", "write_guarded", "send"):
            setattr(br, method, getattr(x42s.SlcanBridge, method).__get__(br))
        start = time.monotonic()
        last = last_wheel = start - 0.15
        pos = [0.0] * 4
        began = None
        if plant is not None:
            plant.connect(br)

        def source():
            nonlocal last, last_wheel, began
            now = time.monotonic()
            if plant is not None:
                plant.poll(now)
            elif now - last > 0.029:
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
                if recorder is not None:
                    recorder.record("rx_line", {"line": br.mechanism_status[1]})
            if plant is not None and now - last_wheel > 0.08:
                plant.feedback(ctrl)
                last_wheel = now
            elif plant is None and now - last_wheel > 0.085:
                for i in range(4):
                    rpm = ctrl.motors[i + 1].target_rpm
                    pos[i] += rpm * (now - last_wheel) * 65536 / 60
                    feed_wheel(ctrl, i + 1, rpm=rpm, position=round(pos[i]))
                last_wheel = now
            if began is None and now - start > 0.6:
                app.toggle_arm()
                if not app.armed:
                    raise AssertionError(
                        (
                            "mock unlock refused",
                            list(app._log_queue)[-4:],
                            app.txt.get("1.0", "end")[-240:],
                        )
                    )
                began = now
                ticks.clear()
            if began is not None:
                if not app.armed:
                    raise AssertionError(
                        (
                            "unexpected lock or expiry",
                            list(app._log_queue)[-4:],
                            app.txt.get("1.0", "end")[-240:],
                        )
                    )
                t = now - began
                actions.clear()
                keys.clear()
                if t < seconds:
                    if plant is not None:
                        gear = plant.controls(t, keys, actions)
                    else:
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
                if hasattr(plant, "observe_keys"):
                    plant.observe_keys(keys)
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
            if blocked:
                raise AssertionError(blocked)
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
            if seconds >= 5 and not vector_live:
                raise AssertionError("no concurrent chassis and three-axis requests")
            if vector_gaps and max(vector_gaps) >= 150:
                raise AssertionError("vector lease expired")
            return {
                "offline": True,
                "seconds": seconds,
                "guarded_writer": True,
                "tx_blocked": len(blocked),
                "turns_requested": turns,
                "uv": len(vectors),
                "concurrent_vectors": len(vector_live),
                "vector_gap_ms": metrics(vector_gaps) if vector_gaps else None,
                "sessions": token,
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


def recorded_run(seconds, plant=None):
    """Include real background JSONL saves and reconcile the offline export."""
    from tempfile import TemporaryDirectory

    from sensor_log import SessionRecorder
    from sensor_log_export import export_session

    with TemporaryDirectory(prefix="linked_test_", dir=HERE.parent) as base:
        recorder = SessionRecorder(
            base, {"data_origin": "offline_test", "profile": "EN1"}
        )
        try:
            measurements = run(seconds, recorder, plant)
        finally:
            recorder.stop("offline_stress")
            if not recorder.wait(10):
                raise AssertionError("writer did not finish")
        saved = recorder.snapshot()
        diag = saved["linked"]
        if not saved["complete"] or saved["dropped"] or saved["error"]:
            raise AssertionError(saved)
        if (
            diag["vectors"] != measurements["uv"]
            or diag["first_alert"]
            or diag["direction_changes"] != measurements["turns_requested"]
        ):
            raise AssertionError(diag)
        export = export_session(recorder.directory, Path(base) / "export")
        if not export["capture_complete"] or export["linked"] != diag:
            raise AssertionError(export)
        measurements["recording"] = {
            "events": saved["written"],
            "dropped": saved["dropped"],
            "csv_rows": export["command_rows"],
            "summary_matches": True,
            "linked": diag,
        }
        return measurements


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("seconds", type=float, nargs="?", default=60.0)
    parser.add_argument("--record", action="store_true")
    options = parser.parse_args()
    runner = recorded_run if options.record else run
    print(json.dumps(runner(options.seconds), ensure_ascii=False))
