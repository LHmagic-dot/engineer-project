"""Drive EN1's C wheel proofs from actual request/reply pairs on the host.

The fixture starts with a prepared, stopped chassis. At time zero disable
its synthetic periodic 80 ms measurements. All subsequent wheel samples
must first cross the simulated serial/CAN interface. No hardware access.
"""

import argparse
import hashlib
import json
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from verify_uart_faults import Cut, linked, x42s
from linked_uart_bench import UartBench, wheel_reply
from verify_yaw_reversal import require, stopped

SPEED, POSITION, HEALTH = 0x35, 0x36, 0x3C
DATA = {
    "speed": (SPEED,),
    "position": (POSITION,),
    "health": (HEALTH,),
    "pair": (POSITION, HEALTH),
    "all": (POSITION, HEALTH),
    "burst": (SPEED, POSITION, HEALTH),
}
SCENARIOS = (
    "healthy",
    *DATA,
    "twice_speed",
    "twice_position",
    "twice_health",
    "persistent_position",
    "persistent_health",
    "persistent_speed",
    "stall",
)
GLOBAL = {"all", "burst"}
LIMITS = (240, 360, 1500)


class Polled(Cut):
    def __init__(self, exe, fault, target, enabled, interval):
        super().__init__(exe, "poll", 0)
        self.fault = fault
        self.target = target
        self.enabled = enabled
        self.interval = interval
        self.due = 20 * interval
        self.omit = DATA.get(fault.split("_")[-1], ())
        self.asked, self.proofs = defaultdict(list), defaultdict(list)
        self.lost = []
        self.injected = None
        self.until = self.due + 2200
        self.none_after_stop = True
        self.finishing = False
        self.stopped_at = None

    def transmit(self, t, done, cmd):
        ms = round(1000 * (done - self.start))
        if cmd.startswith("T"):
            address, code = int(cmd[1:9], 16) >> 8, int(cmd[10:12], 16)
            if code in (SPEED, POSITION, HEALTH):
                if not self.finishing:
                    self.asked[address, code].append(ms)
                self.reply(t, done, "submit", "Z")
                selected = self.fault in GLOBAL or address == self.target
                window = self.interval + 70 if self.fault.startswith("twice_") else 70
                drop = (
                    code in self.omit
                    and selected
                    and self.due <= ms
                    and (self.fault.startswith("persistent_") or ms - self.due < window)
                )
                stall = (
                    code == HEALTH
                    and address == self.target
                    and self.fault == "stall"
                    and 0 <= ms - self.due < 70
                )
                if drop or stall:
                    if self.injected is None:
                        self.injected = ms
                        row = self.rows[-1]
                        require(
                            row.vm == 7
                            and row.j
                            and row.k
                            and row.l
                            and all(getattr(row, f"w{i}") for i in range(1, 5)),
                            ("not in motion", self.fault, row),
                        )
                    if drop:
                        self.lost.append((ms, address, code))
                        return
                # Only a returned measurement refreshes the real C guard.
                row, _ = self.ask(f"@{address}{0x3D if stall else code:02X}", at=done)
                if not self.finishing:
                    self.proofs[address, code].append(ms)
                line = wheel_reply(address, code, row)
                if stall:
                    line = line.replace("3C03016B", "3C03056B")
                self.reply(t, done + 0.0005, f"{code:02X}", line)
                return
        self.sent.append((ms, cmd))
        if (
            self.stopped_at is not None
            and t - self.start >= self.stopped_at / 1000 + 0.002
        ):
            if cmd.startswith(("UR", "UB", "UV")) or (
                cmd.startswith("T") and cmd[10:12] == "F6" and int(cmd[14:18], 16)
            ):
                self.none_after_stop = False
        # An injected wheel outage may legitimately reject the next UV.
        # Deliver the actual negative reply, including any EN1 trip line.
        if self.injected is not None and cmd.startswith("UV"):
            _, answer = self.ask(cmd, at=done)
            self.uv += 1
            if answer != f"UK,V,{cmd[2:10]},{cmd[10:14]}":
                require("ok=0" in answer or "W,ENC" in answer, (cmd, answer))
            self.delivery_delay = self.delays[(self.uv - 1) % len(self.delays)] / 1000
            for part in answer.split():
                self.reply(t, done, "UV", part)
            return
        UartBench.transmit(self, t, done, cmd)

    def on_rejection(self, cmd, row, answer):
        if self.injected is None:
            raise AssertionError((self.fault, "early failure", row, answer))
        if not self.errors_seen:
            self.errors_seen.append((row.ms, cmd, answer[:12]))

    def request(self, ctrl, cycle, clock):
        if self.enabled:
            ctrl._poll_feedback(cycle, clock())
            return
        # Frozen pre-change request cadence for A/B replay on the same C plant.
        for code, period in ((SPEED, 1), (POSITION, 2), (HEALTH, 10)):
            if cycle % period == 0:
                for mid in ctrl.motors:
                    self.br.send(mid << 8, x42s.frame_read(code))

    def drive(self, ctx):
        app, panel, br, ctrl, clock, keys, _, _ = ctx
        self.ask("@000", at=clock())
        self.install(br)
        app.archive_mechanism_fault = lambda row: None
        for ms in range(self.until + 1):
            if ms:
                clock.advance(0.001)
            self.poll(clock())
            if ms % 10 == 0:
                self.ask("-", at=clock())
            cycle, off = divmod(ms, self.interval)
            if off == 0:
                with ctrl._lock:
                    ctrl._refresh_locked(clock())
                br.poll_ops()
                self.request(ctrl, cycle, clock)
            elif off == 50:
                br.poll_ops()
            if ms == 600:
                app.toggle_arm()
                require(app.armed, ("unlock", self.fault, list(app._log_queue)[-4:]))
                app.active = {"forward"}
                keys.update(map(ord, "JKL"))
            if ms % 10 == 0:
                panel.tick()
            if ms % 20 == 0:
                app._drive(clock())
            if ms >= 600 and not app.armed:
                require(
                    self.injected is not None,
                    ("unsolicited lock", ms, list(app._log_queue)[-4:]),
                )
                if self.stopped_at is None:
                    self.stopped_at = ms
            if self.stopped_at is not None:
                require(
                    not app.armed
                    and not any(app.sent.values())
                    and not panel.parallel.busy(),
                    ("resumed", ms, self.stopped_at),
                )
        if self.stopped_at is None:
            require(not self.errors_seen, ("unreported rejection", self.errors_seen))
            require(
                all(app.sent.values()) and self.rows[-1].vm == 7,
                ("partial stop", self.fault, self.rows[-1]),
            )
            app.active.clear()
            keys.clear()
            app.toggle_arm()
        require(not app.armed, self.fault)
        # The real worker keeps polling after Enter lock as the drives
        # coast. Dropping its proof stream during this tail creates a
        # different (communication timeout) test.
        self.finishing = True
        for tail in range(1, 1001):
            clock.advance(0.001)
            self.poll(clock())
            if tail % 10 == 0:
                self.ask("-", at=clock())
            cycle, off = divmod(self.until + tail, self.interval)
            if off in (0, 50):
                br.poll_ops()
            if off == 0:
                self.request(ctrl, cycle, clock)
        return self.check_run()

    def check_run(self):
        require(
            stopped(self.rows[-1]) and self.none_after_stop,
            (self.fault, self.stopped_at, self.rows[-1]),
        )
        if self.fault != "healthy":
            require(self.injected is not None, (self.fault, "injection absent"))
        gaps = []
        for mid in (1, 2, 3, 4):
            gaps.append([])
            for code in (SPEED, POSITION, HEALTH):
                ts = self.proofs[mid, code]
                gaps[-1].append(
                    max(
                        [b - a for a, b in zip(ts[:-1], ts[1:], strict=True)]
                        + [self.until - ts[-1]]
                    )
                )
        locked = self.stopped_at is not None
        should_lock = (
            self.fault.startswith(("persistent_", "twice_"))
            or self.fault == "stall"
            or not self.enabled
            and self.fault not in ("healthy", "speed")
        )
        require(
            locked == should_lock,
            (self.interval, self.fault, self.target, "wrong lock", self.stopped_at),
        )
        if self.enabled and self.fault.startswith("twice_"):
            require(len(self.lost) == 2, ("missing retry injection", self.lost))
        if locked:
            stops = [
                (t, c) for t, c in self.sent if t >= self.injected and c in ("UX", "US")
            ]
            ids = {
                int(c[1:9], 16) >> 8
                for t, c in self.sent
                if t >= self.injected and c.startswith("T") and c[10:12] == "FE"
            }
            require(
                stops
                and ids == {1, 2, 3, 4}
                and 0 <= self.stopped_at - self.injected <= 610,
                (
                    self.fault,
                    "missing stop",
                    stops,
                    ids,
                    self.stopped_at,
                    self.injected,
                ),
            )
        else:
            require(
                all(
                    gap < limit
                    for row in gaps
                    for gap, limit in zip(row, LIMITS, strict=True)
                ),
                (self.fault, gaps),
            )
            if self.fault in DATA:
                require(
                    len(self.lost)
                    == (4 if self.fault in GLOBAL else 1) * len(self.omit),
                    (self.fault, self.lost),
                )
        # Compare the payloads in each command stream separately. Read-only
        # traffic may shift FIFO timing or change interleaving between streams.
        motion = [
            [c for _, c in self.sent if c.startswith("T") and c[10:12] in ("F6", "FE")],
            [c for _, c in self.sent if c.startswith(("UV", "UB", "US", "UX"))],
        ]
        return dict(
            fault=self.fault,
            target=0 if self.fault in GLOBAL else self.target,
            period_ms=self.interval,
            schedule="recheck" if self.enabled else "legacy",
            motion_sha256=hashlib.sha256(
                json.dumps(motion).encode("ascii")
            ).hexdigest(),
            dropped=len(self.lost),
            locked=self.stopped_at is not None,
            lock_after_ms=None
            if self.stopped_at is None
            else self.stopped_at - self.injected,
            max_gap_ms=[max(x[i] for x in gaps) for i in range(3)],
            reads=[
                sum(len(self.asked[j, k]) for j in range(1, 5))
                for k in (SPEED, POSITION, HEALTH)
            ],
            speed_commands=sum(
                c.startswith("T") and c[10:12] == "F6" for _, c in self.sent
            ),
            vectors=self.uv,
            stopped=True,
            unexpected_resume=False,
        )


def run(exe, fault, addr, enabled, interval):
    plant = Polled(exe, fault, addr, enabled, interval)
    try:
        with linked() as ctx:
            return plant.drive(ctx)
    finally:
        plant.close()


def sweep(exe, scenarios, legacy, extended):
    rows = []
    for interval in (100, 105, 110) if extended else (100,):
        clean = None
        for case in scenarios:
            addresses = (
                (1, 2, 3, 4)
                if extended and case not in GLOBAL and case != "healthy"
                else (3,)
            )
            for addr in addresses:
                r = run(exe, case, addr, not legacy, interval)
                if case == "healthy":
                    clean = r
                if clean and not r["locked"]:
                    extra = [
                        0,
                        4 * int("position" == case or case in ("pair", "all", "burst")),
                        4 if case in GLOBAL else int(case in ("health", "pair")),
                    ]
                    require(
                        r["reads"]
                        == [
                            b + inc
                            for b, inc in zip(clean["reads"], extra, strict=True)
                        ],
                        (
                            case,
                            addr,
                            interval,
                            "extra bus traffic",
                            clean["reads"],
                            r["reads"],
                        ),
                    )
                    require(
                        r["motion_sha256"] == clean["motion_sha256"],
                        (
                            case,
                            addr,
                            interval,
                            "changed commands",
                            r["speed_commands"],
                            r["vectors"],
                        ),
                    )
                rows.append(r)
            print(
                interval,
                case,
                len(addresses),
                "trials, last lock after",
                r["lock_after_ms"],
                "ms, last gaps",
                r["max_gap_ms"],
                flush=True,
            )
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("exe", type=Path)
    ap.add_argument("--cases", nargs="+", choices=SCENARIOS, default=SCENARIOS)
    ap.add_argument("--report", type=Path)
    ap.add_argument("--legacy", action="store_true")
    ap.add_argument(
        "--sweep",
        action="store_true",
        help="four addresses and 100/105/110 ms intervals",
    )
    args = ap.parse_args()
    rows = sweep(args.exe, args.cases, args.legacy, args.sweep)
    print(
        "wheel read regression passed",
        len(rows),
        "cases",
        sum(r["locked"] for r in rows),
        "expected locks",
    )
    if args.report:
        args.report.write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
