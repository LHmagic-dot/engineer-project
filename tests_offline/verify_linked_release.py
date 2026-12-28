"""Offline EN1 user-interface recordings, with/without the release-only hint.

Feed only the local virtual plant over a subprocess pipe. Reuse the fresh
feedback, fault checks, excursion definitions and wheel checks of the original
test suite. The old UV sequence is held exactly constant in the comparison.
"""

import argparse
import gzip
import json
import re
import statistics
from itertools import pairwise
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import verify_yaw_reversal as yaw

CASES = ("sync55", "inertia45", "stagger45", "short35", "uneven55", "delay55", "edge40")
EXTENDED = CASES + ("near425", "lag45", "final55", "check45", "check55")
ALLOWED = re.compile(
    r"UBH|US|U\?|UV[A-F0-9]{12}(?:[+-][A-F0-9]{4}){3}|USM[A-F0-9]{12}[1-7][89A-E]"
    r"|PE[A-F0-9]{4}|T00000[1-4]00(?:7F6|4FE)[A-F0-9]+6B"
)


def inspect(events):
    last = -1
    last_uv = None
    pending = {}
    masks, times = [], []
    count = 0
    for t, s in events:
        yaw.require(last <= t < 3600000 and ALLOWED.fullmatch(s), (last, t, s))
        last = t
        if s.startswith("UV"):
            count += 1
            last_uv = s
            times.extend(t - sent for sent in pending.values())
            pending.clear()
        if s.startswith("USM"):
            yaw.require(last_uv and s[3:15] == last_uv[2:14], s)
            mask = int(s[15], 16)
            yaw.require(mask ^ int(s[16], 16) == 15, s)
            masks.append(mask)
            for a, i in enumerate((14, 19, 24)):
                if mask & (1 << a):
                    yaw.require(int(last_uv[i : i + 5], 16) and a not in pending, s)
                    pending[a] = t
    yaw.require(len(events) < 200000 and count and masks, count)
    return {
        "uv": count,
        "masks": len(masks),
        "axes_advanced": len(times),
        "median_ms": statistics.median(times),
        "max_ms": max(times),
        "bits": sorted(set(masks)),
    }


def validate_wheel_poll(events, uart):
    # @ is local test input only. Check every marker and the corroborating
    # read/omission record before sending it to the virtual plant.
    data = uart["wheel_poll"]
    seen = {}
    yaw.require(events[0] == [0, "@000"], "missing switch to polled CAN1")
    for (previous, _), (t, s) in pairwise(events):
        yaw.require(previous <= t < 3600000, "poll time order")
        if s.startswith("@"):
            yaw.require(re.fullmatch(r"@[1-4](?:35|36|3C)", s), s)
            seen.setdefault((int(s[1]), s[2:]), []).append(t)
    drops = data["can_drops"]
    sequences = {p["seq"] for p in uart["full_status_receipts"]}
    yaw.require(
        len(seen) == 12
        and sum(map(len, seen.values())) + len(drops) == data["requests"],
        "read tally",
    )
    yaw.require(drops and len({d["seq"] for d in drops}) == len(drops), "loss sequence")
    for d in drops:
        at = d["at_ms"]
        stamps = seen[d["id"], d["code"]]
        first = next(t for t in stamps if t >= at)
        yaw.require(
            0 < first - at == d["recovered_ms"] < 160 and d["seq"] in sequences, d
        )
    for code, limit in (("35", 240), ("36", 360), ("3C", 1500)):
        worst = max(b - a for mid in range(1, 5) for a, b in pairwise(seen[mid, code]))
        yaw.require(worst == data["max_gap_ms"][code] < limit, (code, worst))
    return {
        "requests": data["requests"],
        "losses": len(drops),
        "while_unconfirmed": sum(d["receipt_pending"] for d in drops),
        "overlap": sum(d["axis_mask"] == 7 and d["wheels_moving"] for d in drops),
        "worst_recovery": max(d["recovered_ms"] for d in drops),
        "max_gap_ms": data["max_gap_ms"],
    }


def compare(exe, directory, case, sample=5):
    with gzip.open(directory / (case + ".json.gz"), "rt", encoding="ascii") as f:
        events = json.load(f)
    detail = directory / (case + ".json")
    if detail.is_file():
        summary = json.loads(detail.read_text(encoding="utf-8-sig"))
    else:
        summary = json.loads((directory / "sessions.json").read_text(encoding="utf8"))[
            case
        ]
    plant = summary["plant"]
    uart = plant.get("uart", {})
    if "wheel_poll" in uart:
        evidence = validate_wheel_poll(events, uart)
        result = inspect([(t, s) for t, s in events if not s.startswith("@")])
        result["wheel_poll"] = evidence
    else:
        result = inspect(events)
    yaw.require(
        summary["offline"]
        and summary["tx_blocked"] == 0
        and not summary["recording"]["dropped"]
        and summary["recording"]["summary_matches"]
        and summary["uv"] == result["uv"] == plant["ack"]
        and result["masks"] == plant["priority_releases"]
        and plant["session_ended"]
        and plant["yaw_disabled"],
        case,
    )
    link = summary["recording"]["linked"]
    yaw.require(
        summary["sessions"] == link["manual_locks"] == 1
        and summary["guarded_writer"]
        and not summary["held_after_stop"]
        and plant["inputs_clear"]
        and plant["clock_wrap"]
        and not plant["unexpected_zero_or_wrong_sign"]
        and link["vectors"] == result["uv"] == plant["uv"]
        and link["direction_changes"] == summary["turns_requested"]
        and summary["F6"] == plant["f6"]
        and not any(
            link[k]
            for k in (
                "faults",
                "release_prompts",
                "blocked",
                "write_errors",
                "stop_events",
                "overflows",
                "first_alert",
                "first_fault",
            )
        ),
        (case, link),
    )
    kw = {
        "sample": sample,
        "origin": 0xFFFFEFFF,
        "inertia": bool(plant.get("inertia")),
        "uneven": bool(plant.get("uneven")),
    }
    rows = yaw.session(exe, events, **kw)
    result.update(yaw.effects(rows))
    if case in EXTENDED:
        result["wheels"] = yaw.wheel_commands(
            events, rows, summary["seconds"], kw["uneven"], kw["inertia"], timed=True
        )
    result["held"] = yaw.sustained_wheels(rows, events)
    result["held"]["max_dip_rpm_per_sample"] = result["held"].pop(
        "max_dip_rpm_per_10ms"
    )
    starts, expired = yaw.inspect_mixed(rows, events)
    yaw.require(not expired, expired[:4])
    result["starts"] = starts
    yaw.require(
        yaw.stopped(rows[-1])
        and result["max_wheel"] <= 40
        and result["max_j"] <= 0.065001,
        case,
    )
    # Drop only USM. The full vectors, EN1 polling and all CAN1 commands
    # keep their timestamps. Any change to a wheel is a regression.
    base = [x for x in events if not x[1].startswith("USM")]
    old = yaw.session(exe, base, **kw)
    yaw.require(len(rows) == len(old) and yaw.stopped(old[-1]), case)
    yaw.require(all(a[25:] == b[25:] for a, b in zip(rows, old)), "wheel trace changed")
    result["equal_wheel_samples"] = len(rows)
    result["axes"] = {k: yaw.assess(rows, events, k, complete=False) for k in "jkl"}
    result["without_release"] = {
        k: yaw.assess(old, base, k, complete=False) for k in "jkl"
    }
    for i, key in enumerate("jkl"):
        ax = result["axes"][key]
        yaw.require(ax["requested"] == summary["turns_requested"][i], (case, ax))
        if summary["hold"] >= 0.45:
            yaw.require(ax["seen"] == ax["changes"] == ax["requested"], (case, ax))
        if case in EXTENDED and sample == 1:
            yaw.require(
                starts[i] == ax["changes"] + 1 == ax["requested"] + 1,
                (case, key, starts),
            )
            if key != "j" or summary["hold"] >= 0.425:
                yaw.require(ax["strict"] == ax["requested"], (case, key, ax))
            if key == "j" and summary["hold"] >= 0.55:
                yaw.require(ax["strict_at_release"] == ax["requested"], (case, ax))
    return result


def expiry(exe):
    """Repeated stop-only frames must never keep motion alive on other axes."""
    cut = 1990
    upstream = [
        (t, s)
        for t, s in yaw.pattern(1800, n=2)
        if t <= cut or t < cut + 720 and not s.startswith("UV")
    ]
    last, uv = [(t, s) for t, s in upstream if s.startswith("UV")][-1]
    cases = []
    for mask in range(1, 8):
        release = f"USM{uv[2:14]}{mask:X}{15 ^ mask:X}"
        probe = [(t, release) for t in range(cut, last + 150, 11)]
        full = [*upstream, *probe, (cut + 1450, "-")]
        rows = yaw.session(exe, full, origin=0xFFFFF800, sample=1, healthy=False)
        yaw.require(
            rows[cut - 1].vm == 7
            and all(abs(getattr(rows[cut - 1], f"w{i}")) >= 10 for i in range(1, 5)),
            mask,
        )
        fault = next(r for r in rows if r.fault or r.pvfault or r.portfault)
        quiet = next(r for r in rows if r.ms >= fault.ms and yaw.stopped(r))
        yaw.require(
            fault.ms - last == 150
            and quiet.ms - cut < 1000
            and rows[-1].fault
            and all(yaw.stopped(r) for r in rows if r.ms >= quiet.ms),
            (mask, fault, quiet),
        )
        cases.append(
            {"mask": mask, "timeout_ms": fault.ms - last, "quiet_ms": quiet.ms - cut}
        )
    return cases


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plant", type=Path)
    parser.add_argument("directory", type=Path)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--cases", nargs="+", choices=EXTENDED + ("tkrelease",))
    group.add_argument(
        "--extended", action="store_true", help="Twelve saved EN1 sessions at 1 ms"
    )
    parser.add_argument("--step", type=int, choices=[1, 5], default=5)
    parser.add_argument("--report", type=Path)
    args = parser.parse_args()
    exe = args.plant.resolve(strict=True)
    result = {"expiry": expiry(exe), "cases": {}}
    print("PASS all 7 release masks retain the 150 ms expiry")
    step = 1 if args.extended else args.step
    for case in EXTENDED if args.extended else args.cases or CASES:
        result["cases"][case] = r = compare(exe, args.directory, case, step)
        j = r["axes"]["j"]
        print(
            case,
            "J min/median/strict",
            j["smallest"],
            j["median"],
            str(j["strict"]) + "/" + str(j["requested"]),
            "wheel checks",
            r["held"]["n"],
        )
    if args.report:
        args.report.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
