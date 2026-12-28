"""Simulated 115200 8N1 link between the actual EN1 control window and C bench.

Two independent byte FIFOs, wheel reads at MotorController cadence and optional
USB delivery delay. Intentionally no serial or probe connection. The virtual
board still receives the underlying plant wheel observations every 80 ms.
The host gets read responses only for queries it transmitted.
"""

import argparse
import json
import sys
import threading
import time
from collections import defaultdict, deque
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from linked_tk_bench import Bench, exercise, stress_ui, x42s
from verify_yaw_reversal import vectors
from mechanism_client import parse_ack, parse_status


def edge_metrics(changes, events):
    """Compare generated JKL key transitions with commands arriving at the MCU."""
    result = {}
    for i, key in enumerate("jkl"):
        spans = []
        held = False
        for t, mask in changes:
            pressed = bool(mask & (1 << i))
            if pressed and not held:
                spans.append([t, None])
            elif held and not pressed:
                spans[-1][1] = t
            held = pressed
        cmd = vectors(events, key)
        if held or len(cmd) != len(spans) or not spans:
            raise AssertionError(("incomplete key history", key, len(cmd), len(spans)))
        down, up = [], []
        for j, ((start, end), (_, sent, released)) in enumerate(
            zip(spans, cmd, strict=True)
        ):
            if (
                released is None
                or not start <= sent <= end <= released
                or j + 1 < len(spans)
                and released >= spans[j + 1][0]
            ):
                raise AssertionError(("mismatched edge", key, j, spans[j], cmd[j]))
            down.append(sent - start)
            up.append(released - end)
        result[key] = {"down": stress_ui.metrics(down), "up": stress_ui.metrics(up)}
    return result


class SerialLane:
    def __init__(self):
        self.free = self.queued = self.total = 0

    def put(self, now, size):
        self.queued = max(self.queued, self.free - now)
        self.free = max(self.free, now) + size * (10 / 115200)
        self.total += size
        return self.free


def wheel_reply(mid, code, row):
    if code in (0x35, 0x36):
        velocity = code == 0x35
        v = getattr(row, ("w" if velocity else "p") + str(mid))
        body = bytes([code, int(v < 0)]) + abs(v).to_bytes(2 if velocity else 4, "big")
    elif code == 0x3C:
        body = bytes([code, 3, 1])
    elif code in (0xF6, 0xFE):
        body = bytes([code, 2])
    else:
        raise ValueError(code)
    data = body + bytes([0x6B])
    return f"T{mid << 8:08X}{len(data)}{data.hex().upper()}"


class UartBench(Bench):
    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        self.wire_lock = threading.RLock()
        self.tx = SerialLane()
        self.rx = SerialLane()
        self.out = deque()
        self.incoming = deque()
        self.delivered = 0
        self.trips = defaultdict(list)
        self.delivery_delay = 0
        self.changes = []

    def observe_keys(self, keys):
        mask = sum(1 << i for i, k in enumerate("JKL") if ord(k) in keys)
        if not self.changes or self.changes[-1][1] != mask:
            self.changes.append([round(1000 * (time.monotonic() - self.start)), mask])

    def connect(self, br):
        super().connect(br)
        br.keepalive = x42s.SlcanBridge.keepalive.__get__(br)
        # The first poll of the mock controller occurred before attaching
        # the sink. Reissue the initial status reads over the same FIFOs.
        for mid in (3, 2, 4, 1):
            br.send(mid << 8, x42s.frame_read(x42s.READ_STATUS))

    def send(self, data):
        with self.wire_lock:
            t = time.monotonic()
            if self.start is None:
                self.start = t
            for line in data.splitlines(keepends=True):
                self.out.append((t, self.tx.put(t, len(line)), line.strip()))

    def reply(self, t, done, kind, answer):
        end = self.rx.put(done, len(answer) + 1)
        # Model ordered USB delivery. An injected driver delay holds up
        # all replies in that direction without tying up the TX lane.
        self.delivered = max(self.delivered, end + self.delivery_delay)
        self.incoming.append((self.delivered, t, kind, answer))

    def transmit(self, t, done, cmd):
        if not cmd:
            return
        if cmd.startswith("T"):
            mid = int(cmd[1:9], 16) >> 8
            code = int(cmd[10:12], 16)
            row, _ = self.ask(cmd if code in (0xF6, 0xFE) else "-", at=done)
            self.reply(t, done, "submit", "Z")
            self.reply(t, done + 0.0005, f"{code:02X}", wheel_reply(mid, code, row))
            return
        _, answer = self.ask(cmd, at=done)
        kind = cmd[:2]
        if cmd.startswith("UV"):
            if answer != f"UK,V,{cmd[2:10]},{cmd[10:14]}":
                raise AssertionError((cmd, answer))
            self.uv += 1
            self.delivery_delay = self.delays[(self.uv - 1) % len(self.delays)] / 1000
        elif cmd.startswith("USM"):
            kind = "USM"
            if answer != "USM,ok=1":
                raise AssertionError((cmd, answer))
        elif cmd.startswith("PE") and not answer.startswith("EN1,"):
            raise AssertionError((cmd, answer))
        self.reply(t, done, kind, answer)

    def poll(self, now):
        if self.failed:
            raise AssertionError(self.failed)
        with self.wire_lock:
            while self.out and self.out[0][1] <= now:
                self.transmit(*self.out.popleft())
            while self.incoming and self.incoming[0][0] <= now:
                _, t, kind, line = self.incoming.popleft()
                self.deliver(now, t, kind, line)

    def deliver(self, now, t, kind, line):
        self.replies += line.startswith("UK,V,")
        self.trips[kind].append(1000 * (now - t))
        x42s.SlcanBridge._handle_line(self.br, line)

    def feedback(self, ctrl):
        # No feed_wheel shortcut. The application's own decoder receives T.
        with self.wire_lock:
            t = time.monotonic()
            self.poll(t)
            row, _ = self.ask("-", at=t)
        for mid in range(1, 5):
            value, since = self.sustained.get(mid, (0, row.ms))
            if abs(value) >= 10 and row.ms - since >= 500:
                self.checked_motion += 1
                self.stalls += getattr(row, "w" + str(mid)) * value <= 0

    def summarize(self):
        # Drain adds virtual time to close the transport. Measure only
        # real polling intervals before the drain.
        trips = {name: stress_ui.metrics(data) for name, data in self.trips.items()}
        stats = super().summarize()
        if self.out or self.incoming or self.br.errors:
            raise AssertionError(
                (
                    "UART pending or rejected",
                    len(self.out),
                    len(self.incoming),
                    self.br.errors,
                )
            )
        for kind in ("35", "36", "3C", "PE", "UV", "U?"):
            if not trips.get(kind, {}).get("n"):
                raise AssertionError(("missing read", kind))
        stats["uart"] = {
            "baud": 115200,
            "tx_bytes": self.tx.total,
            "rx_bytes": self.rx.total,
            "tx_queue_max_ms": round(self.tx.queued * 1000, 3),
            "rx_queue_max_ms": round(self.rx.queued * 1000, 3),
            "request_to_delivery_ms": trips,
            "key_changes": self.changes,
            "key_to_board_ms": edge_metrics(self.changes, self.frames),
        }
        return stats


class MissingReceiptBench(UartBench):
    """Remove isolated compact replies only. Neither USB lane speeds up.

    The compact receipt has occupied its normal FIFO space. The actual window
    has to identify a different proof before it can send another vector.
    """

    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        self.last_query = self.last_loss = -100.0
        self.missing = None
        self.recovered = []

    def reply(self, t, done, kind, answer):
        super().reply(t, done, kind, answer)
        if kind == "U?":
            self.last_query = t
        if kind != "UV":
            return
        if self.missing:
            raise AssertionError("sent another vector without a receipt")
        # Select a live 3-axis command just after a status poll so waiting
        # for the next periodic poll would exceed the normal deadline.
        if (
            self.uv > 11
            and t - self.last_loss >= 2.0
            and 0.010 < t - self.last_query < 0.067
            and all(int(self.frames[-1][1][i : i + 5], 16) for i in (14, 19, 24))
        ):
            self.last_loss = t
            self.incoming.pop()
            _, token, seq = parse_ack(answer)
            self.missing = (t, token, seq)

    def deliver(self, now, t, kind, line):
        if self.missing and kind == "U?":
            sent, token, seq = self.missing
            status = parse_status(line)
            if (
                status
                and status["ok"]
                and not status["fault"]
                and status["va"]
                and status["vd"]
                and status["token"] == token
                and status["vs"] == seq
                and sent <= t <= now < sent + 0.12
            ):
                self.recovered.append(
                    {
                        "seq": seq,
                        "query_ms": round(1000 * (t - sent), 2),
                        "receipt_ms": round(1000 * (now - sent), 2),
                    }
                )
                self.missing = None
                self.replies += 1
        super().deliver(now, t, kind, line)

    def summarize(self):
        # The last all-zero vector may still be in the FIFO when Tk closes.
        # Account for it after the usual explicit transport drain.
        stats = super().summarize()
        confirmed = len(self.trips["UV"])
        if (
            self.missing
            or not self.recovered
            or confirmed + len(self.recovered) != self.uv
        ):
            raise AssertionError(("missing proof", self.missing, confirmed, self.uv))
        stats["uart"]["compact_receipts"] = confirmed
        stats["uart"]["full_status_receipts"] = self.recovered
        return stats


class JointLossBench(MissingReceiptBench):
    """Run both loss modes in one window with a poll-driven CAN1 model.

    @ markers are only for the local C fixture. No periodic observations
    are injected after startup. We drop one measurement on the CAN1 side
    following a suppressed compact UV reply. A complete next read must
    reach the MCU before the original EN1 freshness guard expires.
    """

    def __init__(self, *args, **kw):
        super().__init__(*args, **kw)
        self.challenge = None
        self.waiting = None
        self.received = defaultdict(list)
        self.omitted = []
        self.issued = 0

    def connect(self, br):
        with self.wire_lock:
            self.ask("@000")
            super().connect(br)

    def reply(self, t, done, kind, answer):
        last = self.last_loss
        super().reply(t, done, kind, answer)
        if self.last_loss != last and done - self.start < self.duration - 1.0:
            if self.challenge or self.waiting:
                raise AssertionError(
                    ("unfinished wheel query", self.challenge, self.waiting)
                )
            i = len(self.omitted)
            self.challenge = (
                (3, 2, 4, 1)[i % 4],
                (0x36, 0x35, 0x3C)[i % 3],
                self.missing[2],
            )

    def transmit(self, t, done, cmd):
        if not cmd.startswith("T") or cmd[10:12] not in ("35", "36", "3C"):
            return super().transmit(t, done, cmd)
        mid = int(cmd[1:9], 16) >> 8
        code = int(cmd[10:12], 16)
        ms = round(1000 * (done - self.start))
        self.issued += 1
        self.reply(t, done, "submit", "Z")
        if self.challenge and self.challenge[:2] == (mid, code):
            self.omitted.append(
                {
                    "seq": self.challenge[2],
                    "at_ms": ms,
                    "id": mid,
                    "code": f"{code:02X}",
                    "receipt_pending": bool(self.missing),
                    "wheels_moving": all(
                        getattr(self.rows[-1], f"w{i}") for i in range(1, 5)
                    ),
                    "axis_mask": self.rows[-1].vm,
                }
            )
            self.waiting = self.challenge[:2]
            self.challenge = None
            return
        row, _ = self.ask(f"@{mid}{code:02X}", at=done)
        self.received[mid, code].append(ms)
        if self.waiting == (mid, code):
            gap = ms - self.omitted[-1]["at_ms"]
            if not 0 < gap < 160:
                raise AssertionError(
                    ("wheel response did not recover on next tick", gap)
                )
            self.omitted[-1]["recovered_ms"] = gap
            self.waiting = None
        self.reply(t, done + 0.0005, f"{code:02X}", wheel_reply(mid, code, row))

    def summarize(self):
        data = super().summarize()
        if (
            self.challenge
            or self.waiting
            or not self.omitted
            or len(self.received) != 12
        ):
            raise AssertionError(
                ("incomplete wheel loss", self.challenge, self.waiting)
            )
        from itertools import pairwise

        gaps = {}
        for code, limit in ((0x35, 240), (0x36, 360), (0x3C, 1500)):
            worst = max(
                b - a for i in range(1, 5) for a, b in pairwise(self.received[i, code])
            )
            if worst >= limit:
                raise AssertionError(("wheel age", code, worst))
            gaps[f"{code:02X}"] = worst
        data["uart"]["wheel_poll"] = {
            "requests": self.issued,
            "can_drops": self.omitted,
            "max_gap_ms": gaps,
        }
        return data


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("exe", type=Path)
    ap.add_argument("seconds", type=float)
    ap.add_argument("--hold", type=float, default=0.55)
    ap.add_argument("--neutral", type=float, default=0.075)
    ap.add_argument("--delay", type=int, nargs="+", default=[0, 2, 4, 7, 11, 14])
    ap.add_argument("--capture", type=Path)
    ap.add_argument("--summary", type=Path)
    ap.add_argument("--stagger", action="store_true")
    ap.add_argument(
        "--drop-receipts",
        action="store_true",
        help="drop isolated UK,V responses while retaining full status",
    )
    ap.add_argument(
        "--wheel-drops",
        action="store_true",
        help="inject CAN1 losses during the compact receipt test",
    )
    model = ap.add_mutually_exclusive_group()
    model.add_argument("--inertia", action="store_true")
    model.add_argument("--uneven", action="store_true")
    args = ap.parse_args()
    if args.wheel_drops and not args.drop_receipts:
        ap.error("--wheel-drops requires --drop-receipts")
    for path in (args.capture, args.summary):
        if path and (path.exists() or not path.parent.is_dir()):
            ap.error(f"choose a new file under an existing folder: {path}")
    if (
        args.summary
        and args.capture
        and args.summary.resolve() == args.capture.resolve()
    ):
        ap.error("summary and capture must be distinct")
    if (
        not 10 <= args.seconds <= 1800
        or not 0.32 <= args.hold <= 0.8
        or not 0.05 <= args.neutral <= 0.2
        or not all(0 <= v <= 60 for v in args.delay)
    ):
        ap.error("out of range seconds/hold/neutral/delay")
    result = exercise(
        args.exe,
        args.seconds,
        args.hold,
        args.neutral,
        args.delay,
        args.stagger,
        args.capture,
        args.uneven,
        args.inertia,
        bench_type=(
            JointLossBench
            if args.wheel_drops
            else MissingReceiptBench
            if args.drop_receipts
            else UartBench
        ),
    )
    if args.summary:
        with args.summary.open("x", encoding="utf-8") as out:
            json.dump(result, out, separators=(",", ":"))
            out.write("\n")
    else:
        print(json.dumps(result))


if __name__ == "__main__":
    main()
