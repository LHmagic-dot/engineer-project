"""Keep forward and J/K/L held through a simulated EN1 communication loss.

Use the actual Tk handlers, serial writer/decoders and C virtual board. The
keyboard, clock and transport are local fakes. Never open a serial device.
"""

import argparse
import json
import sys
import threading
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent))
from linked_uart_bench import UartBench, x42s
from encoder_link import EncoderLink
from test_linked_main import linked
from verify_yaw_reversal import require, stopped

MODES = ("proofs", "return", "wire", "speed", "encoder", "vector", "status", "axis")
# Span the 200 ms regular status poll at the normal vector cadence.
CUT_OFFSETS = (0, 40, 80, 120, 160)


class Cut(UartBench):
    def __init__(self, exe, mode, offset):
        super().__init__(exe, 0.55, 0.075, [1, 3, 5, 7])
        self.mode = mode
        self.threshold = 1540 + offset
        self.cut = None
        self.sent = []
        self.errors_seen = []
        self.suppressed = 0

    def on_rejection(self, cmd, row, answer):
        if self.cut is None or row.ms < self.cut:
            super().on_rejection(cmd, row, answer)
        if not self.errors_seen:
            self.errors_seen.append(
                (
                    row.ms,
                    cmd,
                    row.fault,
                    row.pvfault,
                    row.portfault,
                    row.dm_fault,
                    row.timeout,
                    answer,
                )
            )

    def transmit(self, t, done, cmd):
        stamp = round(1000 * (done - self.start))
        self.sent.append((stamp, cmd))
        if self.cut is None and cmd.startswith("UV") and stamp >= self.threshold:
            self.cut = stamp
            row = self.rows[-1]
            require(
                row.vm == 7
                and row.j
                and row.k
                and row.l
                and min(abs(getattr(row, "w" + str(i))) for i in range(1, 5)) >= 10,
                ("not moving at injection", row),
            )
            if self.mode == "vector":
                self.suppressed += 1
                return
        elif self.mode == "wire" and self.cut is not None and stamp < self.cut + 800:
            self.suppressed += 1
            return
        super().transmit(t, done, cmd)

    def deliver(self, now, t, kind, line):
        stamp = round(1000 * (now - self.start))
        if (
            self.cut is not None
            and stamp < self.cut + 800
            and (
                self.mode in ("wire", "return")
                or self.mode == "proofs"
                and kind in ("UV", "U?")
                or self.mode == "axis"
                and kind.startswith("U")
                or self.mode == "status"
                and kind == "U?"
                or self.mode == "speed"
                and kind == "35"
                or self.mode == "encoder"
                and kind == "PE"
            )
        ):
            self.suppressed += 1
            return
        super().deliver(now, t, kind, line)

    def install(self, br):
        def sink(buf):
            self.send(buf.decode("ascii"))
            return len(buf)

        br.encoder_link = EncoderLink()
        br.ser = SimpleNamespace(write=sink)
        br._wlock = threading.Lock()
        br._record = lambda *_: None
        br._reply_cv = threading.Condition()
        br._replies = []
        for name in ("send", "_write", "write_guarded"):
            setattr(br, name, getattr(x42s.SlcanBridge, name).__get__(br))
        self.connect(br)

    def drive(self, ctx):
        app, panel, br, ctrl, clock, keys, _, _ = ctx
        self.install(br)
        # Never persist an injected fault as an on-vehicle fault.
        app.archive_mechanism_fault = lambda row: None
        lock = None
        for ms in range(3651):
            if ms:
                clock.advance(0.001)
            self.poll(clock())
            if ms % 10 == 0:
                self.ask("-", at=clock())
            if ms % 50 == 0:
                br.poll_ops()
            if ms % 100 == 0:
                with ctrl._lock:
                    ctrl._refresh_locked(clock())
                ctrl._poll_feedback(ms // 100, clock())
            if ms == 600:
                app.toggle_arm()
                require(app.armed, ("not armed", list(app._log_queue)[-5:]))
                app.active = {"forward"}
                keys.update(map(ord, "JKL"))
            if ms % 10 == 0:
                panel.tick()
            if ms % 20 == 0:
                app._drive(clock())
            if ms >= 600 and not app.armed and lock is None:
                require(
                    self.cut is not None,
                    ("locked before loss", ms, list(app._log_queue)[-4:]),
                )
                lock = ms
            if lock is not None:
                require(
                    not app.armed
                    and not panel.parallel.busy()
                    and not any(app.sent.values()),
                    (self.mode, "resumed after lock", ms),
                )
        if lock is None:
            raise AssertionError(
                (
                    "no lock",
                    self.mode,
                    self.cut,
                    [
                        (t, c)
                        for t, c in self.sent
                        if t > self.cut and c.startswith("U")
                    ][:12],
                    list(app._log_queue)[-4:],
                )
            )
        return self.check(lock)

    def check(self, lock):
        cut = self.cut
        stops = [(t, c) for t, c in self.sent if t >= cut and c in ("US", "UX")]
        wheel = {
            int(c[1:9], 16) >> 8
            for t, c in self.sent
            if t >= cut and c.startswith("T") and c[10:12] == "FE"
        }
        require(
            self.suppressed
            and wheel == {1, 2, 3, 4}
            and stops
            and 0 <= lock - cut <= 510,
            (self.mode, lock, cut, stops, wheel),
        )
        require(
            not any(
                t > lock + 35
                and (
                    s.startswith(("UV", "UB", "UR"))
                    or s.startswith("T")
                    and s[10:12] == "F6"
                    and int(s[14:18], 16)
                )
                for t, s in self.sent
            ),
            (self.mode, "later motion"),
        )

        def quiet_sample(r):
            return (
                stopped(r) and abs(r.jv) < 0.01 and abs(r.kv) < 0.5 and abs(r.lv) < 0.5
            )

        require(quiet_sample(self.rows[-1]), ("not stopped", self.mode, self.rows[-1]))
        quiet = self.rows[
            1 + max(i for i, r in enumerate(self.rows) if not quiet_sample(r))
        ].ms
        require(quiet - cut < 1200, (self.mode, quiet, self.rows[-1]))
        if self.mode in ("proofs", "vector", "axis"):
            require(
                lock - cut <= 135,
                ("chassis continued past confirmation timeout", self.mode, lock - cut),
            )
        if self.mode in ("proofs", "return", "wire", "vector", "axis"):
            require(
                not any(t > cut and s.startswith("UV") for t, s in self.sent),
                (self.mode, "unconfirmed vector"),
            )
        return {
            "cut_ms": cut,
            "suppressed": self.suppressed,
            "host_lock_after_ms": lock - cut,
            "first_stop_after_ms": stops[0][0] - cut,
            "first_stop": stops[0][1],
            "wheel_stop_ids": sorted(wheel),
            "quiet_by_ms": quiet - cut,
            "latched_after_reconnect": True,
            "first_board_error": self.errors_seen,
        }


def run(exe, mode, offset=0):
    p = Cut(exe, mode, offset)
    try:
        with linked() as ctx:
            return p.drive(ctx)
    finally:
        p.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("exe", type=Path)
    ap.add_argument("--modes", nargs="+", choices=MODES, default=MODES)
    ap.add_argument("--report", type=Path)
    ap.add_argument("--sweep", action="store_true")
    args = ap.parse_args()
    report = {}
    for mode in args.modes:
        records = [
            run(args.exe, mode, offset)
            for offset in (CUT_OFFSETS if args.sweep else [0])
        ]
        report[mode] = records
        print(
            mode,
            len(records),
            "cases, latest lock / quiet sample (ms)",
            max(r["host_lock_after_ms"] for r in records),
            max(r["quiet_by_ms"] for r in records),
            flush=True,
        )
    if args.report:
        args.report.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
