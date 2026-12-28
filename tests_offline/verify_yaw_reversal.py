"""Offline PC -> firmware/CAN bench. No serial, probe or connected board."""

import argparse
import bisect
import gzip
import json
import math
import random
import re
import subprocess
import sys
from collections import namedtuple
from functools import lru_cache
from pathlib import Path
from statistics import mean, median

ROOT = Path(__file__).resolve().parents[1]
REPORT = ROOT / "validation_link_20261226"
sys.path[:0] = [str(ROOT / "tests_offline"), str(ROOT / "pc_remote"), str(REPORT)]
import itertools

from verify import RECHECK, REVERSE, fields, read, require, yaw_trace
from wheel_link_metrics import fit_speeds, wheel_commands

Row = namedtuple(
    "Row",
    "ms fault pvfault portfault state dm_fault vm ready stopped frames2 fast pj pk pl power session j jv jp k kv kp l lv lp frames1 en timeout w1 p1 w2 p2 w3 p3 w4 p4",
)


def unpack(line):
    raw, reply = line.split("|", 1)
    values = raw.split()
    return Row(
        *(float(s) if 16 <= i < 25 else int(s) for i, s in enumerate(values))
    ), reply.strip()


@lru_cache(maxsize=16)
def recorded(name):
    tx = []
    for t, k, p in read(name)["events"]:
        if k != "tx_write":
            continue
        for msg in p["ascii"].split():
            # Use a new virtual session. No raw config, calibration, reset
            # or prepare actions are part of the measured command replay.
            if msg.startswith("UV"):
                msg = "UV00000001" + msg[10:]
            if (
                msg.startswith(("UV", "PE"))
                or msg in ("UBH", "US", "U?")
                or re.fullmatch(r"T00000[1-4]00(?:7F6|4FE)[0-9A-F]+6B", msg)
            ):
                tx.append((round(t * 1000), msg))
    start = next(t for t, s in tx if s == "UBH") - 350
    return [(t - start, s) for t, s in tx if t >= start]


def session(
    exe,
    events,
    *,
    delay=2,
    param=2,
    friction=0.005,
    lag=15,
    origin=1000,
    sample=10,
    healthy=True,
    uneven=False,
    inertia=False,
):
    events = sorted(
        [*events, *((i, "-") for i in range(0, events[-1][0] + 201, sample))],
        key=lambda e: e[0],
    )
    commands = "".join(f"{ms} {s}\n" for ms, s in events)
    p = subprocess.run(
        [
            str(exe),
            str(delay),
            str(param),
            str(friction),
            str(lag),
            str(origin),
            *(["uneven"] if uneven else ["inertia"] if inertia else []),
        ],
        input=commands,
        check=False,
        timeout=30,
        text=True,
        capture_output=True,
    )
    require(p.returncode == 0, (p.returncode, p.stderr[-500:]))
    lines = p.stdout.splitlines()
    require(len(lines) == len(events), (len(events), len(lines), p.stderr[-200:]))
    samples = []
    for (t, s), line in zip(events, lines):
        row, reply = unpack(line)
        require(row.ms == t, (row.ms, t))
        if healthy:
            require(
                not any(
                    (row.fault, row.pvfault, row.portfault, row.dm_fault, row.timeout)
                )
                and "!" not in reply
                and "ok=0" not in reply
                and "TIMEOUT" not in reply,
                (s, row, reply),
            )
            if s.startswith("UV"):
                require(reply == f"UK,V,{s[2:10]},{s[10:14]}", (s, reply, row))
            if s.startswith("USM"):
                require(reply == "USM,ok=1", (s, reply, row))
        if s == "-":
            samples.append(row)
    return samples


def segments(rows, key):
    """Direction-adjusted travel from just before drive to <=200 ms of coast.

    Cut off at the next opposite drive. Works with irregular UI timestamps.
    """
    out = []
    old = 0
    for i, r in enumerate(rows):
        cmd = getattr(r, key)
        sign = (cmd > 0) - (cmd < 0)
        if sign and sign != old:
            out.append([sign, i, i])
        if sign:
            out[-1][2] = i
            old = sign
    answer = []
    for index, (sign, first, last) in enumerate(out):
        next0 = out[index + 1][1] if index + 1 < len(out) else len(rows) - 1
        end = last
        while end < next0 and rows[end + 1].ms <= rows[last].ms + 200:
            end += 1
        scale = 1000 if key == "j" else 0.1
        amplitude = (
            scale
            * sign
            * (
                getattr(rows[end], key + "p")
                - getattr(rows[max(first - 1, 0)], key + "p")
            )
        )
        answer.append((sign, rows[first].ms, round(amplitude, 4), rows[last].ms))
    return answer


def samples(name):
    """Previously recorded 100 Hz yaw trace. Use only fully visible lobes."""
    yaw_trace(name)
    rows = [fields(x) for x in read(name + "_yaw")[1:-1]]
    xyz = [
        (int(r["t"]), int(r["cmd"]) * 1e-6, int(r["p"]) * 1e-6)
        for r in rows
        if r["status"] == "1" and r["txv"] == "1"
    ]
    samples = []
    for i, (t, v, p) in enumerate(xyz):
        if not i or xyz[i - 1][1] != 0 or not v:
            continue
        j = next((j for j in range(i + 1, len(xyz)) if not xyz[j][1]), None)
        if j is None or j + 18 >= len(xyz) or any(x[1] for x in xyz[j : j + 19]):
            continue
        samples.append(xyz[i - 1 : j + 19])
    return samples


def response(series, friction, lag):
    ref = series[0][2]
    pos = vel = 0.0
    errs = []
    for (t, cmd, _), (u, _, p) in itertools.pairwise(series):
        demand = math.copysign(max(0, abs(cmd) - friction), cmd)
        for _ in range(u - t):
            vel += (demand - vel) * (1 - math.exp(-1 / lag))
            pos += vel * 0.001
        errs.append(1000 * (ref + pos - p))
    return errs


def fit():
    # Fit measured command -> encoder response only to the six straight
    # grades. Do not tune the simulated plant to the reversal answer.
    train = [x for n in RECHECK for x in samples(n)]
    validation = [x for n in REVERSE for x in samples(n)]

    def rmse(data, friction, lag):
        return math.sqrt(mean(e * e for x in data for e in response(x, friction, lag)))

    candidates = [
        (rmse(train, f / 10000, t), f / 10000, t)
        for f in range(0, 151, 5)
        for t in (1, 3, 5, 8, 10, 12, 15, 18, 22, 26, 30, 35, 40, 50, 60, 75, 90)
    ]
    rms, f, t = min(candidates)
    return {
        "train": len(train),
        "held_out": len(validation),
        "friction": f,
        "lag": t,
        "train_rmse_mrad": round(rms, 3),
        "test_rmse_mrad": round(rmse(validation, f, t), 3),
        "test_endpoint_errors_mrad": [
            round(response(x, f, t)[-1], 3) for x in validation
        ],
    }


def pattern(hold, neutral=75, n=16, start=1, phase=0, first=820):
    """Regular JKL edges over the project's shaped, changing wheel targets."""
    import drive

    cfg = drive.DriveConfig(
        gears=[20, 30, 40], max_rpm=40, rot_ratio=1.0, strafe_rpm=40
    )
    planner = drive.WheelTrajectory()
    actions = ("forward", "back", "left", "right", "cw", "ccw")
    origin = 120 + phase
    begin = origin + first + neutral
    end = begin + n * (hold + neutral) - neutral
    events = [(0, "PE0001"), (60, "UBH")]
    seq = 0
    next_send = 0
    edges = {origin: start, origin + first: 0, end: 0}
    for i in range(n):
        t = begin + i * (hold + neutral)
        edges[t] = start * (-1 if i % 2 == 0 else 1)
        edges[t + hold] = 0
    sign = 0
    for t in range(end + 1051):
        if t and t % 50 == 0:
            events.append((t, f"PE{t // 50 + 1:04X}"))
        if t % 40 == 0:
            action = (
                {actions[(t // 1500) % 6]} if t < end and t % 1500 < 1220 else set()
            )
            speeds = drive.wheel_speeds(
                *drive.axes_from_actions(action), cfg.gears[(t // 1500) % 3], cfg
            )
            targets = drive.motor_targets(planner.update(speeds, t / 1000), cfg)
            for motor, value in targets.items():
                events.append(
                    (
                        t,
                        f"T{motor << 8:08X}7F6{int(value < 0):02X}{abs(value):04X}0A006B",
                    )
                )
        if origin <= t < end + 750 and (t in edges or t >= next_send):
            sign = edges.get(t, sign)
            seq += 1
            msg = f"UV00000001{seq:04X}{sign * 650:+05X}{sign * 130:+05X}{sign * 130:+05X}"
            events.append((t, msg))
            next_send = t + 60
        if t == end + 750:
            events.append((t, "US"))
    return events


def amplitude_summary(rows, key):
    seg = segments(rows, key)
    a = [p[2] for p in seg[1:]]
    eps = 4 if key == "j" else 0.4
    return {
        "changes": len(a),
        "seen": sum(x >= eps for x in a),
        "strict": sum(x >= 2 * eps for x in a),
        "smallest": min(a, default=None),
        "median": round(median(a), 3) if a else None,
    }


def stopped(row):
    return not any(
        (
            row.j,
            row.k,
            row.l,
            row.vm,
            row.session,
            row.power,
            row.w1,
            row.w2,
            row.w3,
            row.w4,
        )
    )


def vectors(events, key):
    pos = 14 + 5 * "jkl".index(key)
    result = []
    previous = 0
    for t, message in events:
        if message.startswith("USM"):
            if previous and int(message[15], 16) & (1 << "jkl".index(key)):
                result[-1][2] = t
                previous = 0
            continue
        if not message.startswith("UV"):
            continue
        value = int(message[pos : pos + 5], 16)
        sign = (value > 0) - (value < 0)
        if sign != previous:
            if previous:
                result[-1][2] = t
            if sign:
                result.append([sign, t, None])
            previous = sign
    return result


def assess(rows, events, key, *, complete=True):
    commands = vectors(events, key)
    actual = segments(rows, key)
    r = amplitude_summary(rows, key)
    r["requested"] = max(len(commands) - 1, 0)
    if complete:
        require(
            [s[0] for s in commands] == [s[0] for s in actual],
            (key, len(commands), len(actual)),
        )
    if len(commands) == len(actual) and len(actual) >= 2:
        # Distinguish travel by key-up from travel including the braking tail.
        stamps = [x.ms for x in rows]
        delta = []
        lag = []
        for (sgn, start, release), (direction, first, _, _) in zip(
            commands[1:], actual[1:]
        ):
            require(sgn == direction and release is not None, (key, start, release))
            i = max(0, bisect.bisect_left(stamps, first) - 1)
            j = max(i, bisect.bisect_right(stamps, release) - 1)
            scale = 1000 if key == "j" else 0.1
            delta.append(
                sgn
                * scale
                * (getattr(rows[j], key + "p") - getattr(rows[i], key + "p"))
            )
            lag.append(first - start)
        r["median_at_release"] = round(median(delta), 3)
        r["strict_at_release"] = sum(x >= (8 if key == "j" else 0.8) for x in delta)
        r["max_delay_to_drive_ms"] = max(lag)
    return r


def replay_pair(exe, reference, events, **kw):
    old = session(reference, events, **kw)
    new = session(exe, events, **kw)
    # Each actual CAN K/L demand, shaft state, wheel speed and position must
    # match the reference, not only the final excursion or stroke count.
    for r, s in zip(old, new):
        require(r.ms == s.ms and r[19:] == s[19:], ("K/L or wheel mismatch", r, s))
    require(
        len(new) == len(old) and stopped(new[-1]) and stopped(old[-1]),
        ("end", new[-1], old[-1]),
    )
    return old, new


def history(exe, reference, cal):
    by_run = {}
    for tag in (*RECHECK, *REVERSE):
        events = recorded(tag)
        old, new = replay_pair(
            exe, reference, events, friction=cal["friction"], lag=cal["lag"]
        )
        first = segments(old, "j")
        after = segments(new, "j")
        require(new[-1].fast == len(after) - 1 and not old[-1].fast, (tag, after))
        for axis in "jkl":
            result = assess(new, events, axis)
            require(result["strict"] == result["requested"], (tag, axis, result))
        by_run[tag] = {
            "reference_mrad": [s[2] for s in first],
            "candidate_mrad": [s[2] for s in after],
            "j": assess(new, events, "j"),
            "samples": len(new),
            "wheel_frames": new[-1].frames1,
        }

    def middle(key):
        return [v for tag in REVERSE[2:] for v in by_run[tag][key][1:-1]]

    before, after = middle("reference_mrad"), middle("candidate_mrad")
    require(len(before) == len(after) == 8, (before, after))
    require(min(after) >= 8 and min(after) > max(before), after)
    return by_run


def regular(exe, reference, cal):
    results = []
    for hold, neutral in [
        (x, 75) for x in (320, 350, 380, 400, 410, 425, 450, 480, 500, 550, 625, 750)
    ] + [(x, 0) for x in (350, 400, 450, 500, 550)]:
        events = pattern(hold, neutral)
        old, new = replay_pair(
            exe, reference, events, lag=cal["lag"], friction=cal["friction"]
        )
        data = dict(
            hold=hold,
            neutral=neutral,
            reference=assess(old, events, "j", complete=False),
            **{key: assess(new, events, key) for key in "jkl"},
        )
        for key in "jkl":
            q = data[key]
            if hold + neutral >= 525:
                require(q["strict"] == q["requested"] == 16, (hold, neutral, key, q))
        results.append(data)
    return results


def sensitivity(exe):
    cases = [
        (1, 1, 0.0, 5),
        (2, 2, 0.005, 12),
        (3, 3, 0.008, 23),
        (8, 2, 0.010, 30),
        (12, 4, 0.012, 40),
        (7, 3, 0.010, 60),
        (8, 3, 0.018, 90),
    ]
    sweep = []
    for i, (bus, param, friction, lag) in enumerate(cases):
        travel = []
        for tag in REVERSE[2:]:
            rows = session(
                exe, recorded(tag), delay=bus, param=param, friction=friction, lag=lag
            )
            require(stopped(rows[-1]), tag)
            travel.extend(z[2] for z in segments(rows, "j")[1:-1])
        require(len(travel) == 8 and min(travel) > 0, (bus, travel))
        # The last row deliberately explores high friction/lag and is not
        # part of the nominal envelope. Keep its misses in the report.
        if i < len(cases) - 1:
            require(min(travel) >= 8, (bus, travel))
        sweep.append(
            {
                "bus_ms": bus,
                "param_ms": param,
                "deadband": friction,
                "lag_ms": lag,
                "strict": sum(x >= 8 for x in travel),
                "mrad": travel,
            }
        )
    return sweep


def fault_case(exe, case, cut=1990):
    # Lose a stream during a sustained reversed drive. Continue every other
    # request so a host dropout cannot mask failure of another watchdog.
    events = pattern(1800, n=2)
    ev = []
    for i, msg in events:
        if i > cut + 800:
            break
        if i > cut and (case == "all" or msg.startswith(case)):
            continue
        ev.append((i, msg))
    if case in ("#1", "#5", "#6", "UX"):
        ev.append((cut, case))
    ev.append((cut + 1450, "-"))
    rows = session(exe, ev, healthy=False, sample=1)
    start = rows[cut - 1]
    require(
        start.fast
        and start.vm == 7
        and all(abs(getattr(start, "w" + str(i))) >= 10 for i in range(1, 5)),
        start,
    )
    loss = next(
        row for row in rows if row.fault or row.pvfault or row.portfault or row.timeout
    )
    off = next(row for row in rows if row.ms >= loss.ms and stopped(row))
    restart = [row for row in rows if row.ms >= off.ms and not stopped(row)]
    require(
        not restart
        and rows[-1].fault
        and 0 <= loss.ms - cut < 500
        and off.ms - cut < 1000,
        (case, loss, off, rows[-1]),
    )
    return {
        "case": case,
        "detect_ms": loss.ms - cut,
        "shutdown_ms": off.ms - cut,
        "renewed": len(restart),
        "state_fault": rows[-1].fault,
        "dm": loss.dm_fault,
        "mask": loss.timeout,
        "last_vector": max(i for i, msg in ev if msg.startswith("UV") and i <= cut)
        - cut,
        "last_pe": max(i for i, msg in ev if msg.startswith("PE") and i <= cut) - cut,
    }


def guard_tests(exe):
    result = {}
    for case in ("#1", "#5", "#6", "UV", "PE", "T", "UX", "all"):
        d = fault_case(exe, case)
        result[case] = d
        if case in ("all", "UV"):
            require(d["detect_ms"] - d["last_vector"] == 150, d)
        if case == "PE":
            require(d["detect_ms"] - d["last_pe"] == 230 and d["mask"] == 30, d)
        if case == "#1":
            require(d["dm"] == 4 and 90 <= d["detect_ms"] <= 102, d)
        if case == "UX":
            require(d["dm"] == 11 and not d["detect_ms"], d)
        if case in ("#5", "#6"):
            require(d["detect_ms"] <= 300, d)
    return result


def effects(rows):
    def moving(r):
        return min(abs(r.w1), abs(r.w2), abs(r.w3), abs(r.w4)) >= 3

    def together(r):
        return abs(r.jv) >= 0.003 and min(abs(r.kv), abs(r.lv)) >= 1

    return {
        "sample_ms": rows[1].ms - rows[0].ms,
        "all_seven_samples": sum(moving(r) and together(r) for r in rows),
        "driving_samples": sum(moving(r) for r in rows),
        "max_wheel": max(max(abs(r.w1), abs(r.w2), abs(r.w3), abs(r.w4)) for r in rows),
        "max_j": max(abs(r.j) for r in rows),
        "fast_starts": rows[-1].fast,
    }


def sustained_wheels(rows, events):
    """Inspect motor data every 10 ms during each sustained drive request.

    A >=10 RPM request must keep the same direction and stay over the
    threshold for 500 ms. Exclude commanded stops, starts and reversals.
    """
    active = {}
    it = iter((t, m) for t, m in events if m.startswith("T"))
    frame = next(it, None)
    last = {}
    last_tx = {}
    checks = dips = bad = max_dip = max_gap = 0
    # Each measured step must match a distinct recent same-wheel reduction.
    lowered = {}
    unexplained = max_delay = 0
    dip_count = [0] * 4
    for row in rows:
        while frame and frame[0] <= row.ms:
            t, msg = frame
            mid = int(msg[1:9], 16) >> 8
            value = 0
            if msg[10:12] == "F6":
                value = int(msg[14:18], 16) * (-1 if msg[12:14] == "01" else 1)
            prev, at = active.get(mid, (0, t))
            if min(abs(prev), abs(value)) < 10 or prev * value <= 0:
                at = t
                last.pop(mid, None)
                lowered.pop(mid, None)
            elif abs(value) < abs(prev):
                lowered[mid] = (t, abs(prev) - abs(value))
            elif abs(value) > abs(prev):
                lowered.pop(mid, None)
            if prev:
                max_gap = max(max_gap, t - last_tx[mid])
            last_tx[mid] = t
            active[mid] = (value, at)
            frame = next(it, None)
        for mid, (target, at) in active.items():
            if row.ms - at < 500 or abs(target) < 10:
                continue
            rpm = getattr(row, f"w{mid}") * (1 if target > 0 else -1)
            checks += 1
            bad += rpm <= 0
            drop = last.get(mid, rpm) - rpm
            if drop > 0:
                dips += 1
                dip_count[mid - 1] += 1
                ts, reduction = lowered.pop(mid, (-1000, 0))
                if drop > reduction or row.ms - ts > 25:
                    unexplained += 1
                else:
                    max_delay = max(max_delay, row.ms - ts)
            max_dip = max(max_dip, drop)
            last[mid] = rpm
    require(checks and not bad and not unexplained, (checks, bad, unexplained))
    return {
        "n": checks,
        "zero_or_wrong_sign": bad,
        "negative_steps": dips,
        "steps_by_can_id": dip_count,
        "unexplained_steps": unexplained,
        "max_delay_after_commanded_drop_ms": max_delay,
        "max_dip_rpm_per_10ms": max_dip,
        "max_gap_after_nonzero_ms": max_gap,
    }


def wheel_comparison(exe, events, current):
    """Isolate the final steady interval of each artificial wheel mismatch.

    The F6 timetags and direction bits stay fixed. Starting 1.1 s after
    the first nonzero word, compare with equal wheel commands at the
    observed LF plateau. Preserve each acceleration, release and stop.
    Compare signed progress since the start of the launch just before
    braking. This experiment is about motor counts only.
    """
    launches = []
    first = None
    for idx, (t, s) in enumerate(events):
        if not s.startswith("T"):
            continue
        mid = int(s[1:9], 16) >> 8
        mag = int(s[14:18], 16) if s[10:12] == "F6" else 0
        if mag:
            if first is None:
                first = t
                batch = []
            batch.append((idx, t, mid, mag))
        elif first is not None:
            launches.append((first, t, batch))
            first = None
    require(first is None and len(launches) == 19, "incomplete artificial launches")
    alt = list(events)
    for n, (first, stop, batch) in enumerate(launches):
        speed = 20 + 10 * ((n // 6) % 3)
        steady = [r for r in batch if r[1] >= first + 1100]
        require(
            stop - first >= 2000 and {m for _, _, m, _ in steady} == {1, 2, 3, 4}, n
        )
        require(
            {v for _, _, m, v in steady if m == 2} == {speed}
            and all(speed - 2 <= v <= speed for _, _, _, v in steady),
            n,
        )
        for idx, t, m, v in steady:
            s = events[idx][1]
            alt[idx] = (t, s[:14] + f"{speed:04X}" + s[18:])
    equal = session(exe, alt, origin=0xFFFFEFFF, lag=15, uneven=True)
    require(len(equal) == len(current) and stopped(equal[-1]), "equal wheel stop")
    require(all(a[:25] == b[:25] for a, b in zip(current, equal)), "independent JKL")

    def span(rows, first, stop):
        a, b = rows[(first - 1) // 10], rows[(stop - 1) // 10]
        delta = [abs(getattr(b, f"p{i}") - getattr(a, f"p{i}")) for i in range(1, 5)]
        return max(delta) - min(delta)

    results = [
        [20 + 10 * ((n // 6) % 3), span(equal, first, stop), span(current, first, stop)]
        for n, (first, stop, _) in enumerate(launches)
    ]
    return {
        "columns": ["rpm", "equal_end_span", "sync_end_span"],
        "rows": results,
        "narrower": sum(x[2] < x[1] for x in results),
        "median_equal": median(x[1] for x in results),
        "median_sync": median(x[2] for x in results),
    }


def trace_pair(exe, reference, path):
    with gzip.open(path, "rt", encoding="ascii") as stream:
        events = json.load(stream)
    require(
        events
        and all(
            0 <= t < 3600000
            and isinstance(s, str)
            and re.fullmatch(
                r"U[BHVS?0-9A-F+\-]+|PE[0-9A-F]{4}|T00000[1-4]00(?:7F6|4FE)[0-9A-F]+6B",
                s,
            )
            for t, s in events
        ),
        path.name,
    )
    require(
        len(events) < 200000
        and all(events[i][0] <= events[i + 1][0] for i in range(len(events) - 1)),
        path.name,
    )
    old, new = replay_pair(
        exe,
        reference,
        events,
        origin=0xFFFFEFFF,
        lag=15,
        uneven=path.name == "uneven.json.gz",
        inertia=path.name == "inertia.json.gz",
    )
    result = dict(
        frames=len(events),
        sustained=sustained_wheels(new, events),
        reference=assess(old, events, "j", complete=False),
        **{k: assess(new, events, k, complete=False) for k in "jkl"},
        **effects(new),
    )
    durations = {
        "sync55.json.gz": 300,
        "sync45.json.gz": 90,
        "edge35.json.gz": 90,
        "stagger55.json.gz": 90,
        "uneven.json.gz": 60,
        "inertia.json.gz": 137,
    }
    if path.name in durations:
        result["drive_intervals"] = wheel_commands(
            events,
            new,
            durations[path.name],
            path.name == "uneven.json.gz",
            path.name == "inertia.json.gz",
        )
    if path.name == "uneven.json.gz":
        result["wheel_comparison"] = wheel_comparison(exe, events, new)
        require(
            result["wheel_comparison"]["narrower"] == 19
            and result["sustained"]["max_dip_rpm_per_10ms"] <= 1,
            result,
        )
    else:
        require(not result["sustained"]["negative_steps"], result)
    require(
        result["all_seven_samples"] > 0
        and result["max_wheel"] <= 40
        and result["max_j"] <= 0.065001,
        result,
    )
    return result


def jittered(exe):
    # Every offset within the 39 ms K/L slot cycle, balanced directions.
    # Vary CAN turnaround, drag, first-order lag, host jitter and clock wrap.
    cases = []
    for phase in range(39):
        for hold in (350, 450, 550):
            g = random.Random(1000 * hold + phase)
            events = []
            last = -1
            for t, msg in pattern(hold, 75, 12, (-1) ** phase, phase):
                if msg.startswith("UV"):
                    t = max(last + 1, t + g.randint(-12, 23))
                    last = t
                events.append((t, msg))
            events.sort(key=lambda e: e[0])
            bus = (1, 2, 5, 7, 10)[phase % 5]
            friction = 0.003 + (phase % 8) * 0.001
            lag = 9 + (phase % 9) * 3
            rows = session(
                exe,
                events,
                delay=bus,
                friction=friction,
                lag=lag,
                origin=0xFFFFF51F if phase % 2 else 1000,
            )
            q = {k: assess(rows, events, k) for k in "jkl"}
            movement = effects(rows)
            require(movement["all_seven_samples"] and stopped(rows[-1]), (phase, hold))
            require(
                movement["max_j"] <= 0.065001 and movement["max_wheel"] <= 40, movement
            )
            require(
                movement["fast_starts"] == 12 and q["j"]["smallest"] >= 0,
                (phase, hold, q),
            )
            if hold == 550:
                require(min(q[k]["strict"] for k in q) == 12, (phase, hold, q))
            cases.append(
                dict(
                    hold=hold,
                    phase=phase,
                    bus_ms=bus,
                    lag_ms=lag,
                    deadband=friction,
                    **{k: [q[k][x] for x in ("seen", "strict", "smallest")] for k in q},
                )
            )
    return cases


def interrupted_starts(exe):
    """Leave off the long first press. A dropped precheck must not replay."""
    results = []
    for phase in (0, 13, 26, 38):
        for delay, param in ((2, 2), (3, 3), (6, 4), (8, 6)):
            for hold in (350, 450, 550):
                events = pattern(hold, 75, 6, (-1) ** phase, phase, first=hold)
                rows = session(exe, events, delay=delay, param=param, lag=12, sample=1)
                cmds = vectors(events, "j")
                legs = segments(rows, "j")
                check = tuple((u[0], u[1], u[2]) for u in cmds)
                require(stopped(rows[-1]), (delay, param, phase, hold))
                # A cancelled first leg must never start on the next key.
                for sign, first, _, _ in legs:
                    require(
                        any(
                            direction == sign and start <= first <= release
                            for direction, start, release in check
                        ),
                        (hold, phase, delay, param, first, sign, check),
                    )
                require(
                    len(legs) >= len(cmds) - 1, (hold, phase, delay, param, len(legs))
                )
                require(
                    [x[0] for x in legs] == [x[0] for x in cmds[-len(legs) :]],
                    (legs, cmds),
                )
                results.append(
                    {
                        "hold": hold,
                        "phase": phase,
                        "bus_ms": delay,
                        "param_ms": param,
                        "legs": len(legs),
                        "first_direction": legs[0][0],
                        "observed": sum(x[2] >= 4 for x in legs),
                        "strict": sum(x[2] >= 8 for x in legs),
                    }
                )
    return results


def mixed_case(seed):
    """Asynchronous UV edges with independent per-axis dwell and release gaps.

    Base wheel/PE schedules remain valid. Resolve state at the next permitted
    send and discard superseded edges, as the desktop sender does.
    """
    seconds = 12
    rng = random.Random(27541 + seed)
    duration = seconds * 1000
    offset = 120 + seed % 39
    edges = {}
    for axis in range(3):
        when = offset
        sign = (-1) ** ((seed >> axis) & 1)
        first = True
        while when < duration:
            edges.setdefault(when, {})[axis] = sign
            hold = (
                860
                if first
                else rng.choice(
                    [70, 120, 180, 270, 350, 350, 425, 450, 475, 550, 615, 725, 815]
                )
            )
            gap = rng.choice([0, 0, 17, 28, 60, 75, 90, 115, 135])
            when += hold
            edges.setdefault(min(when, duration), {})[axis] = 0
            when += gap
            sign *= -1
            first = False
    base = pattern(550, 75, n=seconds * 2)
    final = duration + 1000
    events = []
    for ts, s in base:
        if ts > final:
            break
        if s.startswith("UV"):
            continue
        if s.startswith("T") and ts >= duration:
            s = s[:12] + "0000000A006B"
        events.append((ts, s))
    state = [0, 0, 0]
    seq = 0
    last = -1000
    ready = 0
    modified = False
    for ms in range(offset, duration + 760):
        if ms in edges:
            for k, value in edges[ms].items():
                state[k] = value
            modified = True
        if (modified or ms - last >= 46) and ms >= ready:
            seq += 1
            events.append(
                (
                    ms,
                    f"UV00000001{seq:04X}"
                    + "".join(
                        f"{mul * sgn:+05X}" for mul, sgn in zip((650, 130, 130), state)
                    ),
                )
            )
            last = ms
            ready = ms + rng.choice((14, 16, 30, 32, 46, 62, 77))
            modified = False
    events.append((duration + 760, "US"))
    events.sort(key=lambda x: x[0])
    kw = {
        "delay": rng.choice((1, 2, 3, 6, 8, 10)),
        "param": rng.choice((2, 3, 4, 6)),
        "friction": rng.uniform(0.003, 0.010),
        "lag": rng.randint(9, 42),
        "origin": (0xFFFFEFFF + seed) & 0xFFFFFFFF,
        "sample": 1,
    }
    return events, kw


def inspect_mixed(rows, events):
    """A new nonzero command must agree with the last received sign.

    The virtual tick executes before lines with the same timestamp. Braking
    a previous nonzero output is allowed. Starting again after release or
    crossing zero without a zero command is reported separately.
    """
    targets = [0, 0, 0]
    prior = [0, 0, 0]
    def requests():
        values = [0, 0, 0]
        for ts, s in events:
            if s.startswith("UV"):
                values = [int(s[i:i + 5], 16) for i in (14, 19, 24)]
            elif s.startswith("USM"):
                mask = int(s[15], 16)
                values = [0 if mask & (1 << i) else v for i, v in enumerate(values)]
            elif s in ("US", "UX"):
                values = [0, 0, 0]
            else:
                continue
            yield ts, values
    vectors0 = requests()
    edge = next(vectors0, None)
    starts = [0, 0, 0]
    expired = []
    for row in rows:
        while edge and edge[0] < row.ms:
            targets = edge[1]
            edge = next(vectors0, None)
        for i, v in enumerate((row.j, row.k, row.l)):
            if v and prior[i] * v <= 0:
                starts[i] += 1
                if v * targets[i] <= 0 or prior[i]:
                    expired.append((row.ms, i, prior[i], v, targets[i]))
            prior[i] = v
    return starts, expired


def irregular_runs(exe, count=117):
    """Exercise three repetitions of the full 39 ms axis slot cycle."""
    starts = [0, 0, 0]
    n_rows = simultaneous = 0
    max_k = max_l = 0
    sent = edges = 0
    for seed in range(count):
        events, kw = mixed_case(seed)
        rows = session(exe, events, **kw)
        rises, expired = inspect_mixed(rows, events)
        require(
            not expired and min(rises) > 0 and stopped(rows[-1]),
            (seed, rises, expired[:4], rows[-1]),
        )
        active = effects(rows)
        require(
            active["max_wheel"] <= 40
            and active["max_j"] <= 0.065001
            and active["all_seven_samples"] > 0,
            (seed, active),
        )
        starts = [x + y for x, y in zip(starts, rises)]
        max_k = max(max_k, max(abs(x.k) for x in rows))
        max_l = max(max_l, max(abs(x.l) for x in rows))
        simultaneous += active["all_seven_samples"]
        sent += sum(s.startswith("UV") for _, s in events)
        edges += sum(len(vectors(events, k)) for k in "jkl")
        n_rows += len(rows)
    return {
        "seeds": count,
        "step_ms": 1,
        "samples": n_rows,
        "transmitted_vectors": sent,
        "requested_strokes": edges,
        "drive_starts": starts,
        "late_or_uncommanded_starts": 0,
        "peak_demand_rpm": {"lift": max_k / 10, "extend": max_l / 10},
        "simultaneous_ms": simultaneous,
    }


def run(exe, reference, traces, *, irregular=False):
    cal = fit()
    require(
        cal["train"] == 6 and cal["held_out"] == 9 and cal["test_rmse_mrad"] < 1.5, cal
    )
    report = {
        "offline": True,
        "calibration": cal,
        "wheel_calibration": fit_speeds(exe, session, recorded, stopped),
        "history": history(exe, reference, cal),
        "regular": regular(exe, reference, cal),
        "sensitivity": sensitivity(exe),
        "guards": guard_tests(exe),
        "interrupted_starts": interrupted_starts(exe),
        "jitter": jittered(exe),
        "traces": {},
    }
    if irregular:
        report["irregular"] = irregular_runs(exe)
    for path in traces:
        result = trace_pair(exe, reference, path)
        report["traces"][path.name] = result
        if path.name in ("inertia.json.gz", "edge35.json.gz"):
            for axis in "jkl":
                q = result[axis]
                require(q["changes"] == q["requested"], (path, axis, q))
                if path.name == "inertia.json.gz" or axis != "j":
                    require(q["seen"] == q["requested"], (path, axis, q))
        if path.name in (
            "sync55.json.gz",
            "stagger55.json.gz",
            "uneven.json.gz",
            "sync45.json.gz",
        ):
            for axis in "jkl":
                q = result[axis]
                require(
                    q["requested"] == q["changes"] == q["strict"],
                    (path, axis, q),
                )
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("exe", type=Path)
    p.add_argument("reference", type=Path)
    p.add_argument("--report", type=Path)
    p.add_argument("--trace", type=Path, nargs="*", default=[])
    p.add_argument("--irregular", action="store_true")
    args = p.parse_args()
    report = run(
        args.exe.resolve(),
        args.reference.resolve(),
        args.trace,
        irregular=args.irregular,
    )
    if args.irregular:
        print("1 ms irregular input audit", report["irregular"])
    if args.report:
        args.report.write_text(
            json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf8"
        )
    for field in ("reference_mrad", "candidate_mrad"):
        values = [
            val for tag in REVERSE[2:] for val in report["history"][tag][field][1:-1]
        ]
        print(
            field,
            "8 short middle legs",
            min(values),
            round(median(values), 4),
            max(values),
        )
    for hold in (350, 450, 550):
        cases = [c for c in report["jitter"] if c["hold"] == hold]
        print(
            hold,
            "ms x",
            12 * len(cases),
            "reversals/axis, J/K/L strict:",
            *[sum(c[k][1] for c in cases) for k in "jkl"],
        )
    print(
        "PASS: 10 measured schedules, 17 regular patterns, 7 plant variants,",
        "117 jittered patterns, 48 interrupted-start cases, 8 fault injections,",
        len(report["traces"]),
        "Tk replays",
    )
    print("Offline model only. No board, physical motion or OPS measurements.")


if __name__ == "__main__":
    main()
