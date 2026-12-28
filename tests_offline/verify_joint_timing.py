"""Hardware-free timing sweeps for EN1, real ParallelClient and host-compiled C firmware.

The child process is the simulated CAN/drive plant. There is no serial code here.
"""

import argparse
import itertools
import json
import random
import subprocess
import sys
from collections import deque
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import verify_yaw_reversal as yaw
from parallel_client import ParallelClient


def isolation(exe):
    """Vary key-up across all three 13 ms slots, compare unselected axes to a held run."""
    cases = []
    fields = (slice(16, 19), slice(19, 22), slice(22, 25))
    for phase in range(39):
        start = (-1) ** phase
        at = 120 + phase + 16 * 60 + 16
        cut = 120 + phase + 2120
        baseline = yaw.pattern(550, n=0, start=start, phase=phase, first=2120)
        previous = [s for t, s in baseline if t < at and s.startswith("UV")][-1]
        kw = {
            "origin": (0xFFFFFFFF - at - 240) & 0xFFFFFFFF,
            "sample": 1,
            "delay": (1, 2, 3, 6)[phase % 4],
            "param": 2 + (phase % 3),
            "lag": 12 + phase % 10,
        }
        kept = yaw.session(exe, baseline, **kw)
        yaw.require(
            yaw.stopped(kept[-1])
            and kept[at].vm == 7
            and min(abs(getattr(kept[at], k)) for k in "jkl") > 0.05,
            phase,
        )
        for mask in range(1, 8):
            hint = f"USM{previous[2:14]}{mask:X}{mask ^ 15:X}"
            ev = [(at, hint), (at + 7, hint)]
            for t, s in baseline:
                if at < t < cut and s.startswith("UV"):
                    pol = 0 if t - at < 75 else -1
                    s = s[:14] + "".join(
                        f"{start * x * (pol if mask & (1 << i) else 1):+05X}"
                        for i, x in enumerate((650, 130, 130))
                    )
                ev.append((t, s))
            ev.sort(key=lambda item: item[0])
            rows = yaw.session(exe, ev, **kw)
            yaw.require(
                len(kept) == len(rows)
                and yaw.stopped(rows[-1])
                and all(a[25:] == z[25:] for a, z in zip(rows, kept)),
                (phase, mask, "wheel mismatch"),
            )
            starts, late = yaw.inspect_mixed(rows, ev)
            yaw.require(
                not late
                and starts == [1 + int(bool(mask & (1 << i))) for i in range(3)],
                (phase, mask, starts, late[:4]),
            )
            waits = []
            for i, k in enumerate("jkl"):
                if mask & (1 << i):
                    zero = next(x.ms for x in rows[at:cut] if not getattr(x, k))
                    change = next(
                        x.ms for x in rows[zero:cut] if getattr(x, k) * start < 0
                    )
                    yaw.require(
                        all(getattr(x, k) == 0 for x in rows[zero:change]),
                        (phase, mask, k, "restart"),
                    )
                    waits.append([zero - at, change - at])
                else:
                    idx = fields[i]
                    diff = next(
                        (
                            (a.ms, a[idx], z[idx])
                            for a, z in zip(rows, kept)
                            if a[idx] != z[idx]
                        ),
                        None,
                    )
                    yaw.require(diff is None, (phase, mask, k, diff))
                    waits.append(None)
            cases.append([phase, mask, waits])
    summary = {}
    for i, k in enumerate("jkl"):
        times = [delays[i] for _, _, delays in cases if delays[i]]
        yaw.require(
            len(times) == 156
            and max(z for z, _ in times) <= 140
            and max(c for _, c in times) <= 420
            and min(c - z for z, c in times) > 0,
            k,
        )
        summary[k] = {
            "tested": len(times),
            "min_zero_reverse_ms": [min(t) for t in zip(*times)],
            "max_zero_reverse_ms": [max(t) for t in zip(*times)],
        }
    return {
        "runs": len(cases),
        "axes": summary,
        "changed_unselected": 0,
        "changed_can1": 0,
    }


def wire(exe, hold, phase, n=8, *, adverse=False, neutral=75, observe=None):
    """Drive the C parser from current keys, with FIFO-delayed C acknowledgements."""
    step = (0, 55, 110)[phase % 3]
    start = 120 + phase
    end = start + 820 + n * (hold + neutral) + 2 * step
    last = end + 1210
    fixed = {}
    # The regular planner supplies all wheel and EN1 feedback-poll times.
    for t, cmd in yaw.pattern(hold, neutral=neutral, n=n + 2, phase=phase):
        if t > last or not cmd.startswith(("PE", "T")):
            continue
        if t >= end and cmd.startswith("T"):
            cmd = cmd[:12] + "0000000A006B"
        fixed.setdefault(t, []).append(cmd)
    rng = random.Random(10000 * hold + phase)
    kw = {
        "delay": (1, 2, 3, 6, 8, 10)[phase % 6],
        "param": 2 + (phase % 4),
        "friction": (3 + phase % 8) * 0.001,
        "lag": 9 + (phase % 9) * 3,
        "origin": 0xFFFFFFFF - 2200 - phase,
        "sample": 1,
        "inertia": bool(phase % 2),
    }
    if adverse:
        kw.update(delay=10, param=5, friction=0.010, lag=33, inertia=True)
    launch = [
        str(exe),
        *(str(kw[k]) for k in ("delay", "param", "friction", "lag", "origin")),
    ]
    if kw["inertia"]:
        launch.append("inertia")
    queued = deque()
    events = []
    ack_delays = (10, 39, 75, 84, 8, 52, 18)
    scans = []
    uv_count = 0
    ack_deadline = 0
    releases = 0
    next_scan = start
    next_read = 40
    held = set()

    def send(cmd):
        nonlocal uv_count, ack_deadline, releases
        cmd = cmd.strip()
        events.append((now, cmd))
        proc.stdin.write(f"{now} {cmd}\n")
        proc.stdin.flush()
        reply = proc.stdout.readline()
        yaw.require(reply, (hold, phase, now, cmd))
        r, answer = yaw.unpack(reply)
        yaw.require(
            not (r.fault or r.pvfault or r.portfault or r.dm_fault or r.timeout)
            and "!" not in answer
            and "ok=0" not in answer
            and "TIMEOUT" not in answer,
            (hold, phase, cmd, r, answer),
        )
        if cmd.startswith("UV"):
            delay = ack_delays[(uv_count + phase) % len(ack_delays)]
            uv_count += 1
            yaw.require(answer == f"UK,V,{cmd[2:10]},{cmd[10:14]}", answer)
        elif cmd.startswith("USM"):
            yaw.require(answer == "USM,ok=1", answer)
            releases += 1
            return
        elif cmd in ("U?", "UBH", "US"):
            delay = 8 + phase % 11
            yaw.require(answer.startswith("U,ok=1,"), (cmd, answer))
        else:
            yaw.require(cmd.startswith(("PE", "T")), cmd)
            return
        ack_deadline = max(now + delay, ack_deadline)
        queued.append((ack_deadline, answer))

    with subprocess.Popen(
        launch,
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        text=True,
        encoding="ascii",
    ) as proc:
        client = ParallelClient(
            send, lambda: "drive", axis_efforts=(650, 130, 130), keyboard_hold=True
        )
        client.sample(set(), False, 0.0)
        for now in range(last + 1):
            for cmd in fixed.get(now, ()):
                send(cmd)
            if now == next_read:
                send("U?")
                next_read += 100
            if now == end + 700 and client.busy():
                client.cancel()
            if now != next_scan or now >= end + 700:
                continue
            scans.append(now)
            next_scan += rng.choice((9, 10, 10, 10, 11, 11, 12, 14, 18, 22))
            sec = now / 1000
            while queued and queued[0][0] <= now:
                _, line = queued.popleft()
                client.receive(line, sec, sample_before_close=True)
            keys = set()
            negative = False
            for i in range(3):
                local = now - start - i * step
                if local < 0:
                    continue
                cycle, offset = divmod(local - 820 - neutral, hold + neutral)
                if local < 820 or (0 <= cycle < n and offset < hold):
                    keys.add(i)
                    if i not in held:
                        negative = bool((phase + (0 if local < 820 else cycle + 1)) % 2)
            client.sample(keys, negative, sec)
            client.tick(sec, prompt_edges=True)
            if now < end:
                yaw.require(
                    client.busy() and not client.blocked,
                    (hold, phase, now, client.phase, client.status, events[-6:]),
                )
            held = keys
        proc.stdin.close()
        yaw.require(proc.wait(timeout=3) == 0 and not proc.stdout.read(), (hold, phase))
    yaw.require(
        sum(cmd == "UBH" for _, cmd in events) == 1
        and not any(cmd == "US" and t < end for t, cmd in events),
        (phase, hold, "unexpected lock"),
    )
    rows = yaw.session(exe, events, **kw)
    starts, late = yaw.inspect_mixed(rows, events)
    yaw.require(not late and yaw.stopped(rows[-1]), (phase, hold, late[:3], rows[-1]))
    results = [yaw.assess(rows, events, k) for k in "jkl"]
    yaw.require(
        starts == [n + 1] * 3 and all(r["requested"] == n for r in results),
        (hold, phase, starts, results),
    )
    effect = yaw.effects(rows)
    yaw.require(
        effect["all_seven_samples"]
        and effect["max_wheel"] <= 40
        and effect["max_j"] <= 0.065001,
        effect,
    )
    yaw.require(all(r["strict"] == n for r in results[1:]), (hold, phase, results))
    if hold >= 450:
        yaw.require(results[0]["strict"] == n, (hold, phase, results[0]))
    if hold >= 550:
        yaw.require(results[0]["strict_at_release"] == n, (hold, phase, results[0]))
    # Ground truth for the virtual *key* release. A delayed scan must
    # not count motion between the scheduled release and the MCU command.
    by_key = {}
    for i, key in enumerate("jkl"):
        legs = yaw.segments(rows, key)[1:]
        units = 1000 if i == 0 else 0.1
        values = []
        for number, (sign, first, _, _) in enumerate(legs, 1):
            up = start + i * step + 820 + number * (hold + neutral)
            begin = max(0, first - 1)
            yaw.require(rows[up].ms == up and rows[begin].ms == begin, (key, up))
            field = key + "p"
            distance = getattr(rows[max(up, begin)], field) - getattr(
                rows[begin], field
            )
            values.append(sign * units * distance)
        by_key[key] = {
            "minimum": round(min(values), 5),
            "strict": sum(v >= (8 if i == 0 else 0.8) for v in values),
            "n": len(values),
        }
    if observe is not None:
        # A second host-only plant may consume an already validated trace.
        # Its behaviour cannot feed back into the keyboard session above.
        observe(tuple(events), dict(kw), rows)
    return {
        "key_up": by_key,
        "neutral": neutral,
        "hold": hold,
        "phase": phase,
        "uv": uv_count,
        "releases": releases,
        "longest_scan": max(y - x for x, y in itertools.pairwise(scans)),
        "motion": effect["all_seven_samples"],
        "axes": results,
    }


def summary(cases):
    def axis_summary(index):
        cells = [row["axes"][index] for row in cases]
        return {
            "changes": sum(s["changes"] for s in cells),
            "seen": sum(s["seen"] for s in cells),
            "strict": sum(s["strict"] for s in cells),
            "strict_at_release": sum(s["strict_at_release"] for s in cells),
            "min_amplitude": min(s["smallest"] for s in cells),
            "worst_phase": min(cases, key=lambda q: q["axes"][index]["smallest"])[
                "phase"
            ],
            "max_delay_to_drive_ms": max(s["max_delay_to_drive_ms"] for s in cells),
        }

    return {
        "sessions": len(cases),
        "max_scan_ms": max(r["longest_scan"] for r in cases),
        "uv": sum(r["uv"] for r in cases),
        "masks": sum(r["releases"] for r in cases),
        "simultaneous_ms": sum(r["motion"] for r in cases),
        **{k: axis_summary(i) for i, k in enumerate("jkl")},
    }


def stress(exe):
    report = {"isolation": isolation(exe)}
    print(
        "PASS 273 release subsets across 39 offsets, duplicate releases, rollover, untouched axes"
    )
    for label, holds in (
        ("mixed", (350, 400, 425, 450, 550)),
        ("adverse", (425, 450, 475, 500, 525, 550)),
    ):
        report[label] = {}
        for hold in holds:
            cells = [wire(exe, hold, p, adverse=label == "adverse") for p in range(39)]
            result = summary(cells)
            report[label][str(hold)] = result
            j = result["j"]
            print(
                label,
                hold,
                "J at release / incl. braking / total",
                j["strict_at_release"],
                j["strict"],
                j["changes"],
                "min",
                j["min_amplitude"],
                "mrad",
                flush=True,
            )
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fixture", type=Path)
    parser.add_argument("--report", type=Path)
    args = parser.parse_args()
    results = stress(args.fixture.resolve(strict=True))
    if args.report:
        args.report.write_text(
            json.dumps(results, indent=2, allow_nan=False) + "\n", encoding="utf8"
        )
