"""Offline Tk-to-C integration. Subprocess pipes are the entire transport."""

import argparse
import gzip
import json
import statistics
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [
    str(ROOT / name)
    for name in ("tests_offline", "pc_remote", "validation_link_20261226")
]
import stress_ui
import x42s
from test_keyboard_drive import feed_wheel
from verify_yaw_reversal import segments, unpack


class Bench:
    def __init__(
        self,
        exe,
        hold,
        neutral,
        delay,
        stagger=False,
        config=(2, 2, 0.005, 15),
        uneven=False,
        inertia=False,
    ):
        self.start = None
        self.hold = hold
        self.neutral = neutral
        self.delays = delay
        self.stagger = stagger
        self.uneven = uneven
        self.inertia = inertia
        self.adjustments = {}
        self.launch = None
        self.pending = deque()
        self.frames = []
        self.scans = []
        self.rows = []
        self.gears = set()
        self.moves = set()
        self.sustained = {}
        self.checked_motion = self.stalls = 0
        self.lock = threading.Lock()
        self.uv = 0
        self.replies = 0
        self.last_ack = 0
        self.failed = None
        self.proc = subprocess.Popen(
            [
                str(exe),
                *map(str, config),
                str(0xFFFFEFFF),
                *(["uneven"] if uneven else ["inertia"] if inertia else []),
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
        )

    def close(self):
        self.proc.stdin.close()
        try:
            result = self.proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()
            raise
        finally:
            self.proc.stdout.close()
        if result:
            raise RuntimeError(f"plant exited with status {result}")

    def ask(self, cmd, drain=False, *, at=None):
        with self.lock:
            current = time.monotonic() if at is None else at
            if self.start is None:
                self.start = current
            ms = (
                self.rows[-1].ms + 160
                if drain
                else round(1000 * (current - self.start))
            )
            self.proc.stdin.write(f"{ms} {cmd}\n")
            line = self.proc.stdout.readline()
            if not line:
                raise RuntimeError("no reply from host fixture")
            r, answer = unpack(line)
            if cmd.startswith("T") and cmd[10:12] in ("F6", "FE"):
                mid = int(cmd[1:9], 16) >> 8
                old, since = self.sustained.get(mid, (0, ms))
                value = (
                    int(cmd[14:18], 16) * (-1 if cmd[12:14] == "01" else 1)
                    if cmd[10:12] == "F6"
                    else 0
                )
                if min(abs(value), abs(old)) < 10 or value * old <= 0:
                    since = ms
                self.sustained[mid] = (value, since)
            if cmd != "-":
                self.frames.append((ms, cmd))
            if not self.rows or self.rows[-1].ms != ms:
                self.rows.append(r)
            else:
                self.rows[-1] = r
            if (
                any((r.fault, r.pvfault, r.portfault, r.dm_fault, r.timeout))
                or "!" in answer
                or "ok=0" in answer
            ):
                self.on_rejection(cmd, r, answer)
            return r, answer

    def on_rejection(self, cmd, row, answer):
        self.failed = (cmd, row, answer)
        raise AssertionError(self.failed)

    def connect(self, br):
        self.br = br
        br.tx_acks = 0
        br.poll_ops = x42s.SlcanBridge.poll_ops.__get__(br)
        br._write("U?\r")

    def send(self, data):
        cmd = data.strip()
        if not cmd or (cmd.startswith("T") and cmd[10:12] not in ("F6", "FE")):
            return
        _, answer = self.ask(cmd)
        if cmd.startswith("USM") and answer != "USM,ok=1":
            raise AssertionError(("release receipt", cmd, answer))
        if cmd.startswith("UV"):
            if answer != f"UK,V,{cmd[2:10]},{cmd[10:14]}":
                raise AssertionError((cmd, answer))
            self.uv += 1
            # Delay returning the actual MCU acknowledgment, never the UI.
            self.last_ack = (
                time.monotonic() + self.delays[(self.uv - 1) % len(self.delays)] / 1000
            )
        if cmd.startswith("U"):
            self.pending.append((self.last_ack, answer))
        else:
            if cmd.startswith("PE") and not answer.startswith("EN1,"):
                raise AssertionError((cmd, answer))
            x42s.SlcanBridge._handle_line(self.br, answer)

    def poll(self, now):
        if self.failed:
            raise AssertionError(self.failed)
        while self.pending and self.pending[0][0] <= now:
            _, line = self.pending.popleft()
            self.replies += line.startswith("UK,V,")
            x42s.SlcanBridge._handle_line(self.br, line)

    def feedback(self, ctrl):
        row, _ = self.ask("-")
        for mid in range(1, 5):
            value, since = self.sustained.get(mid, (0, row.ms))
            if abs(value) >= 10 and row.ms - since >= 500:
                self.checked_motion += 1
                self.stalls += getattr(row, "w" + str(mid)) * value <= 0
            feed_wheel(
                ctrl,
                mid,
                rpm=getattr(row, "w" + str(mid)),
                position=getattr(row, "p" + str(mid)),
            )

    def track_sync(self, app):
        if not app.active or not app.armed:
            self.launch = None
            return
        if self.launch is None:
            self.launch = str(len(self.adjustments) + 1)
            self.adjustments[self.launch] = {
                "action": sorted(app.active),
                "gear": app.gear,
                "samples": 0,
                "ticks": 0,
                "max_trim": 0,
            }
        launch = self.adjustments[self.launch]
        sync = app.sync
        trim = max(sync.reduction.values())
        launch.update(
            samples=max(launch["samples"], sync.samples),
            ticks=launch["ticks"] + int(trim > 0),
            max_trim=max(launch["max_trim"], trim),
        )

    def controls(self, t, keys, actions):
        # Let the first enable finish. Thereafter no extra dwell, replay
        # or pulse extension. Shift affects only the current new key edges.
        period = self.hold + self.neutral
        if t < 0.8:
            keys.update(map(ord, "JKL"))
        elif t >= 0.8 + self.neutral:
            delta = t - 0.8 - self.neutral
            for axis, code in enumerate(map(ord, "JKL")):
                x = delta - (0.11 * axis if self.stagger else 0)
                # Omit a final truncated stroke to avoid crediting partial motion.
                if (
                    x >= 0
                    and x % period < self.hold
                    and t - x % period + self.hold <= self.duration
                ):
                    keys.add(code)
            if int(delta / period) % 2 == 0:
                keys.add(16)
        # The extra interval permits a full stop and a fresh sync origin.
        cycle = 3.2 if self.uneven else 1.65
        elapsed = t
        if self.inertia:
            # Repeat all six driving directions at each gear before and
            # after increasing the neutral interval from 220 to 720 ms.
            t = t % 68.4
            if t >= 29.7:
                t -= 29.7
                cycle = 2.15
        if t % cycle < (2.2 if self.uneven else 1.43) and not (
            self.inertia and self.duration - elapsed < 1.43 - t % cycle
        ):
            action = ("forward", "back", "left", "right", "cw", "ccw")[
                int(t / cycle) % 6
            ]
            actions.add(action)
            self.moves.add(action)
        # Six directions at each of the three real manual presets.
        gear = int(t / (cycle * 6)) % 3
        self.gears.add(20 + 10 * gear)
        return gear

    def summarize(self):
        summary = {}
        # The app already locked and the controller has closed. Finish the
        # simulated in-flight replies and disable proof without another motion.
        before_drain = self.replies
        self.poll(time.monotonic() + 0.160)
        stop, _ = self.ask("-", drain=True)
        if self.uv != self.replies or self.stalls or stop.power:
            raise AssertionError(("drain", self.uv, self.replies, self.stalls, stop))
        if any(
            (
                stop.session,
                stop.vm,
                stop.j,
                stop.k,
                stop.l,
                stop.w1,
                stop.w2,
                stop.w3,
                stop.w4,
            )
        ):
            raise AssertionError(("nonzero after stop", stop))
        for key, eps in zip("jkl", (4, 0.4, 0.4)):
            legs = segments(self.rows, key)
            amplitudes = [leg[2] for leg in legs[1:]]
            summary[key] = {
                "changed": len(amplitudes),
                "seen": sum(x >= eps for x in amplitudes),
                "seen_strict": sum(x >= 2 * eps for x in amplitudes),
                "minimum": min(amplitudes, default=None),
                "median": round(statistics.median(amplitudes), 4)
                if amplitudes
                else None,
                "negative": sum(x < 0 for x in amplitudes),
                "below_quarter_threshold": sum(x < eps / 4 for x in amplitudes),
            }
        summary.update(
            scan_ms=stress_ui.metrics(
                [
                    1000 * (self.scans[i] - self.scans[i - 1])
                    for i in range(1, len(self.scans))
                ]
            ),
            f6=stop.frames1,
            can2=stop.frames2,
            fast=stop.fast,
            uv=self.uv,
            ack=self.replies,
            priority_releases=sum(c.startswith("USM") for _, c in self.frames),
            delivered_before_drain=before_drain,
            wheel_samples_over_10rpm_after_500ms=self.checked_motion,
            unexpected_zero_or_wrong_sign=self.stalls,
            yaw_disabled=not stop.power,
            gears=sorted(self.gears),
            directions=sorted(self.moves),
            max_wheel=max(
                abs(getattr(row, "w" + str(i)))
                for row in self.rows
                for i in range(1, 5)
            ),
            max_j=max(abs(row.j) for row in self.rows),
            clock_wrap=stop.ms > 4096,
            session_ended=not stop.session,
            inputs_clear=True,
        )
        if self.inertia:
            summary["inertia"] = True
        if self.uneven:
            summary["uneven"] = list(self.adjustments.values())
            if not any(s["ticks"] for s in summary["uneven"]):
                raise AssertionError("no active wheel-sync correction")
        return summary


def exercise(
    exe,
    seconds,
    hold,
    neutral,
    delay,
    stagger=False,
    capture=None,
    uneven=False,
    inertia=False,
    *,
    bench_type=Bench,
):
    bench = bench_type(exe, hold, neutral, delay, stagger, uneven=uneven, inertia=inertia)
    bench.duration = seconds
    try:
        result = stress_ui.recorded_run(seconds, plant=bench)
        result["plant"] = bench.summarize()
        summary = result["plant"]
        if (
            summary["uv"] != result["uv"]
            or summary["max_j"] > 0.065001
            or summary["max_wheel"] > 40
        ):
            raise AssertionError(summary)
        if hold >= 0.55 and neutral >= 0.075:
            for k, requested in zip("jkl", result["turns_requested"]):
                if min(summary[k]["changed"], summary[k]["seen"]) < requested:
                    raise AssertionError(("missing reversal", k, summary[k], requested))
        # Store only simulated wire times and commands. Replay the same host
        # timing against both C builds without hardware or a second Tk loop.
        if capture:
            with gzip.open(capture, "wt", encoding="ascii") as out:
                json.dump(bench.frames, out, separators=(",", ":"))
        result.update(hold=hold, neutral=neutral, delay=delay, stagger=stagger)
        return result
    except Exception:
        print(
            "Last messages",
            bench.frames[-8:],
            "last state",
            bench.rows[-1:] or None,
            "failed",
            bench.failed,
            file=sys.stderr,
        )
        raise
    finally:
        bench.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("exe", type=Path)
    parser.add_argument("seconds", type=float)
    parser.add_argument("--capture", type=Path)
    parser.add_argument("--hold", type=float, default=0.55)
    parser.add_argument("--neutral", type=float, default=0.075)
    parser.add_argument("--delay", type=int, nargs="+", default=[8, 15, 23, 41, 62])
    parser.add_argument("--stagger", action="store_true")
    model = parser.add_mutually_exclusive_group()
    model.add_argument("--uneven", action="store_true")
    model.add_argument("--inertia", action="store_true")
    args = parser.parse_args()
    print(
        json.dumps(
            exercise(
                args.exe,
                args.seconds,
                args.hold,
                args.neutral,
                args.delay,
                args.stagger,
                args.capture,
                args.uneven,
                args.inertia,
            )
        )
    )
