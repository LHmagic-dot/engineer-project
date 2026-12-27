"""Replay linked drives against the live Python guards and (optionally) the C harness.

The wire replay uses archived records. Separate models reuse their scan and
ACK timings for synthetic key chords and rollover. No OS keys, ports or threads.
PC event times include serial latency. They are not MCU or physical stop times.
"""

import re
import subprocess
import sys
import time
from bisect import bisect_right
from collections import Counter
from pathlib import Path
from statistics import median
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [
    str(ROOT / "pc_remote"),
    str(ROOT / "validation_link_20261226"),
    str(ROOT / "tests_offline"),
]

import x42s
from encoder_link import EncoderLink
from mechanism_client import parse_ack, parse_status
from ops_guard import DriveBinding
from parallel_client import ParallelClient
from test_parallel_client import status
from verify import RECHECK, REVERSE, read, require, wire


def decode_frame(s):
    frame = bytes.fromhex(s[10:])
    require(len(frame) == int(s[9]) and frame[-1] == x42s.CHECK, s)
    if frame[0] in (0x35, 0x36, 0xF6):
        require(frame[1] in (0, 1), s)
        end = 4 if frame[0] == 0xF6 else -1
        value = int.from_bytes(frame[2:end], "big") * (-1 if frame[1] else 1)
    elif frame[0] == 0x3C:
        value = int.from_bytes(frame[1:-1], "big")
    else:
        require(frame == x42s.FRAME_STOP, s)
        value = 0
    return int(s[6]), s[10:12], value


def press_latency(period, ack_delay, first, reverse, prompt):
    """Synthetic added-axis edge halfway through one observed UI period."""
    out = []
    c = ParallelClient(
        out.append, lambda: "drive", axis_efforts=(650, 130, 130), keyboard_hold=True
    )
    flags = {"mix": 1, "uack": 1, "jh": 1, "ymax": 5000, "xhost": 1}
    c.receive(status(**flags), 0.0)
    c.sample(set(), False, 0.0)
    c.sample({first}, False, 0.01)
    c.receive(status(token=1, va=1, vd=1, **flags), 0.025)
    c.tick(0.025, prompt_edges=prompt)
    require(c.in_flight and c.sequence == 1 and out[0] == "UBH\r", out)
    out.clear()
    expected = [650, 130, 130]
    if reverse:
        expected = [v if a == first else -v for a, v in enumerate(expected)]
    acknowledged = False
    for i in range(1, 64):
        age = period * i
        at = 0.025 + age
        if not acknowledged and age >= ack_delay:
            c.receive("UK,V,00000001,0001", 0.025 + ack_delay)
            acknowledged = True
        c.sample({0, 1, 2}, reverse, at)
        c.tick(at, prompt_edges=prompt)
        require(c.linked and c.phase == "active", (period, ack_delay, out))
        if out:
            require(
                acknowledged
                and out
                == ["UV000000010002" + "".join(f"{v:+05X}" for v in expected) + "\r"],
                out,
            )
            return 1000 * (age - period / 2)
    raise AssertionError("held axes not sent")


def timing_report(cases):
    before = []
    after = []
    for j, (period, ack) in enumerate(cases):
        trials = [
            press_latency(period, ack, j % 3, bool(j % 2), fast)
            for fast in (False, True)
        ]
        require(trials[1] <= trials[0], (j, trials))
        before.append(trials[0])
        after.append(trials[1])

    def stats(samples):
        return tuple(
            round(x, 2)
            for x in (
                median(samples),
                sorted(samples)[int(0.95 * len(samples))],
                max(samples),
            )
        )

    faster = sum(a < b for a, b in zip(after, before))
    require(len(cases) == 622 and faster > 0 and median(after) < median(before), faster)
    print(
        f"PASS modelled chord onset: {faster}/{len(cases)} sooner, none later, "
        f"median/p95/max ms {stats(before)} -> {stats(after)}",
        flush=True,
    )


def mixed_rollover(cases):
    """Virtual key scans and ACKs through a full 16-bit session, no real I/O."""
    out = []
    effort = (650, 130, 130)
    flags = {"mix": 1, "uack": 1, "jh": 1, "ymax": 5000, "xhost": 1}
    client = ParallelClient(
        out.append, lambda: "drive", axis_efforts=effort, keyboard_hold=True
    )
    client.receive(status(**flags), 0.0)
    client.sample(set(), False, 0.0)
    client.sample({0, 1, 2}, False, 0.01)
    require(out == ["UBH\r"], out)
    out.clear()
    now = 0.025
    client.receive(status(token=1, va=1, vd=1, **flags), now)
    request, last = effort, (0, 0, 0)
    seq = sent = mixed = changes = fallback = 0
    next_ack = None
    last_status = now
    worst_gap = last_write = 0.0
    for i in range(400000):
        # Repeat samples from the measured periods and round trips. Every
        # eleventh ACK comes via status only; inject an older ACK at each write.
        if next_ack is not None and now >= next_ack:
            if sent % 11:
                client.receive(f"UK,V,00000001,{seq:04X}", next_ack)
            else:
                client.receive(status(1, 1, seq, vd=1, vm="07", **flags), next_ack)
                last_status = next_ack
                fallback += 1
            require(not client.in_flight, ("ACK", sent))
            next_ack = None
        if now - last_status >= 0.18 and next_ack is None:
            client.receive(status(1, 1, seq, vd=1, vm="07", **flags), now)
            last_status = now
        if sent >= 65538 and next_ack is None:
            break
        keys = {a for a, size in enumerate((17, 23, 31)) if (i + 4) % size > a} or {0}
        shift = i % 7 in (1, 3, 4)
        sign = -1 if shift else 1
        # A held axis retains its direction when Shift changes.
        request = tuple(
            (request[a] or sign * e) if a in keys else 0 for a, e in enumerate(effort)
        )
        change = request != last
        was_pending = next_ack is not None
        client.sample(keys, shift, now)
        client.tick(now, prompt_edges=True)
        require(
            client.linked and not client.blocked and tuple(client.values) == request, i
        )
        if change and not was_pending:
            require(out, ("extra scan", i))
        if out:
            require(not was_pending and len(out) == 1, ("double send", i))
            seq = (seq + 1) & 65535
            expected = (
                f"UV00000001{seq:04X}" + "".join(f"{v:+05X}" for v in request) + "\r"
            )
            require(out.pop() == expected, ("stale vector", sent))
            worst_gap = max(worst_gap, now - last_write)
            last, last_write = request, now
            mixed += min(last) < 0 < max(last)
            changes += change
            next_ack = now + cases[sent % len(cases)][1]
            sent += 1
            client.receive(f"UK,V,00000001,{(seq - 1) & 65535:04X}", now)
            require(client.in_flight, ("old ACK", sent))
        now += cases[i % len(cases)][0]
    require(
        sent == 65538 and mixed and changes and worst_gap < 0.15,
        (sent, mixed, changes, worst_gap),
    )
    client.sample(set(), False, now)
    client.tick(now, prompt_edges=True)
    require(out == ["UV000000010003+0000+0000+0000\r"], out)
    now += 0.05
    client.receive(
        status(1, 1, 3, vd=1, busy=0, vm="00", **flags), now, sample_before_close=True
    )
    client.sample(set(), False, now)
    client.tick(now, prompt_edges=True)
    require(out[1:] == ["US\r"] and not client.busy() and not any(client.values), out)
    print(
        f"PASS mixed 16-bit wrap: {sent} vectors, {mixed} mixed signs, {changes} changes, "
        f"{fallback} status ACKs, {sent} stale ACKs ignored, max gap {1000 * worst_gap:.2f} ms, "
        f"{now:.1f} s simulated, zero then stop",
        flush=True,
    )


def replay(name, summary, timing):
    a = read(name)
    verified = wire(a)
    ui_t = [q[0] for q in a["ui"] if q[1]]
    start = next(t for t, k, _ in a["events"] if k == "authorize")
    events = [
        (t, k, p)
        for t, k, p in a["events"]
        if k in ("tx_write", "rx_line", "normal_release")
    ]
    events.extend((q[0], "ui", q) for q in a["ui"] if q[1])
    events.sort(key=lambda x: x[0])
    # Bypass constructors intentionally. A missing input or attempted live
    # transmission must fail the replay, never try a serial fallback.
    bridge = x42s.SlcanBridge.__new__(x42s.SlcanBridge)
    bridge.encoder_v1 = bridge._running = True
    bridge.encoder_link = EncoderLink()
    bridge.errors = 0
    ctrl = x42s.MotorController.__new__(x42s.MotorController)
    ctrl.bridge = bridge
    ctrl.log = lambda msg: require(False, (name, msg))
    ctrl.motors = {i: x42s.MotorState(i) for i in range(1, 5)}
    bridge.on_frame = ctrl._on_frame
    binding = DriveBinding()
    data = []
    sampled = None
    token = None
    sequence = 0
    active = False
    pe = en = uv = uk = f6 = 0
    turnaround = {}
    now = 0.0

    def deny(*args):
        raise AssertionError("unexpected output from a read-only replay")

    # This is a read-only wire replay. Mirror session fields from recorded
    # commands rather than pretending that UI and axis timers were synchronous.
    client = ParallelClient(deny, deny)
    first_vector = verified["vectors"][0]

    def output_check(axis_check=None):
        require(active, (name, now, "out of session"))
        failure = binding.check(
            bridge, controller=ctrl, sampled_at=sampled, axis_check=axis_check
        )
        require(not failure, (name, now, failure))
        summary["guarded"] += 1
        summary["max_ui_us"] = max(summary["max_ui_us"], round(1e6 * (now - sampled)))

    with patch.object(time, "monotonic", lambda: now):
        for now, kind, payload in events:
            ms = round(1000 * (now - start))
            if kind == "ui":
                if sampled is None:
                    require(
                        not binding.begin(bridge, linked=True), (name, now, "begin")
                    )
                    active = True
                require(active and not payload[7], (name, now, "key blocked"))
                sampled = now
                require(
                    binding.sample_input(now, any(payload[4])), (name, now, "lease")
                )
                continue
            if kind == "normal_release":
                active = False
                binding.end()
                continue
            if kind == "rx_line":
                s = payload["line"]
                if s.startswith(("T", "EN1,", "U,", "UK,V,")):
                    bridge._handle_line(s)
                if s.startswith("EN1,"):
                    en += 1
                    require(bridge.encoder_link._sample is not None, (name, now, "EN1"))
                    if active:
                        require(not binding.check(bridge), (name, now, "EN1 break"))
                elif s.startswith("UK,V,"):
                    ack = parse_ack(s)
                    require(ack in turnaround, (name, now, s))
                    sent = turnaround.pop(ack)
                    elapsed = now - sent
                    require(0 <= elapsed < 0.120, (name, elapsed))
                    # For each recorded round trip, fix the synthetic scan at
                    # the immediately preceding full UI interval for both runs.
                    j = bisect_right(ui_t, sent) - 1
                    require(j >= 1 and ui_t[j] > ui_t[j - 1], (name, j))
                    timing.append((ui_t[j] - ui_t[j - 1], elapsed))
                    uk += 1
                elif re.fullmatch(r"T00000[1-4]00(?:535|736|43C)[0-9A-F]+6B", s):
                    i, op, v = decode_frame(s)
                    data.append((ms, i, op, v))
                elif re.fullmatch(r"T00000[1-4]003(?:F6|FE|F3)..6B", s):
                    require(s[12:14] == "02", s)
                    summary["motor_acks"] += 1
                continue
            for cmd in filter(None, payload["ascii"].split("\r")):
                if cmd.startswith("PE"):
                    poll_id = int(cmd.removeprefix("PE"), 16)
                    if not pe:
                        bridge.encoder_link._token = (poll_id - 1) & 65535
                    require(
                        bridge.encoder_link.request() == cmd + "\r", (name, now, cmd)
                    )
                    pe += 1
                    data.append((ms, 0, "PE", poll_id))
                elif re.fullmatch(r"T00000[1-4]00(?:7F6|4FE)[0-9A-F]+6B", cmd):
                    i, op, v = decode_frame(cmd)
                    if op == "F6":
                        f6 += 1
                        if v:
                            output_check()
                            summary["moving_f6"] += 1
                    data.append((ms, i, op, v))
                elif cmd == "UBH":
                    client.phase = "arming"
                    client.token = parse_status(bridge.mechanism_status[1])["token"]
                    client.values = list(first_vector)
                    output_check(client.permits_write)
                    data.append((ms, 0, "UB", 0))
                elif cmd.startswith("UV"):
                    if token is None:
                        token = int(cmd[2:10], 16)
                    sequence = (sequence + 1) & 65535
                    require(
                        int(cmd[2:10], 16) == token and int(cmd[10:14], 16) == sequence,
                        cmd,
                    )
                    values = tuple(int(cmd[i : i + 5], 16) for i in (14, 19, 24))
                    client.phase = "active"
                    client.token = token
                    client.values = list(values)
                    output_check(client.permits_write)
                    turnaround["V", token, sequence] = now
                    uv += 1
                    data.append((ms, 0, "UV", sequence, *values))
                elif cmd == "US":
                    data.append((ms, 0, "US", 0))
    require(
        not active
        and not turnaround
        and pe == en == verified["en"]
        and uv == uk == verified["uv"],
        name,
    )
    summary.update(legs=1, pe=pe, uv=uv, f6=f6)
    return [f"{a['rpm']} {len(data)}", *(" ".join(map(str, q)) for q in data)]


def main():
    lines = []
    timing = []
    summary = Counter()
    with patch("serial.Serial", side_effect=AssertionError("offline only")):
        for name in RECHECK + REVERSE:
            lines.extend(replay(name, summary, timing))
        timing_report(timing)
        mixed_rollover(timing)
    require(
        summary["guarded"] == 2136
        and summary["moving_f6"] == 1504
        and summary["f6"] == 1728
        and summary["motor_acks"] == 1864,
        summary,
    )
    print("PASS EN1 wire replay", dict(summary), flush=True)
    if len(sys.argv) > 1:
        require(sys.argv[1:] == ["--with-c"], "expected --with-c")
        exe = ROOT / "cmake-build-debug" / "host_tests" / "recorded_link.exe"
        subprocess.run(
            [str(exe)],
            input=("\n".join(lines) + "\n").encode("ascii"),
            check=True,
            timeout=40,
        )


if __name__ == "__main__":
    main()
