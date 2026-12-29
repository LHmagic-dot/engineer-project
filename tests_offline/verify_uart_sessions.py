"""Replay the saved keyboard/115200 sessions at 1 ms using only a host C fixture.

Stored key transitions are generated before Tk reads them. Board events are
timestamped at the end of their UART transmission. Preserve both on replay.
"""

import argparse
import gzip
import json
import sys
from pathlib import Path
from statistics import median

sys.path.insert(0, str(Path(__file__).resolve().parent))
import verify_yaw_reversal as yaw
from linked_uart_bench import edge_metrics
from verify_linked_release import compare

CASES = (
    "drive55",
    "heavy45",
    "loss55",
    "offset55",
    "quick40",
    "quick35",
    "joint45",
    "joint55",
    "endurance",
)


def at_key_up(rows, changes, key):
    bit = 1 << "jkl".index(key)
    releases = [
        t
        for (_, prior), (t, mask) in zip(changes[:-1], changes[1:], strict=True)
        if prior & bit and not mask & bit
    ]
    legs = yaw.segments(rows, key)
    yaw.require(len(releases) == len(legs) > 1, (key, len(releases), len(legs)))
    values = []
    threshold, scale = (8, 1000) if key == "j" else (0.8, 0.1)
    for end, (sign, start, _, _) in zip(releases[1:], legs[1:], strict=True):
        yaw.require(
            rows[end].ms == end and rows[start].ms == start, "non-millisecond grid"
        )
        first = max(start - 1, 0)
        position = key + "p"
        # The interval before actuator drive is never credited to a new stroke.
        value = (
            sign
            * scale
            * (
                getattr(rows[max(first, end)], position)
                - getattr(rows[first], position)
            )
        )
        values.append(value)
    return {
        "strict": sum(v >= threshold for v in values),
        "minimum": round(min(values), 4),
        "median": round(median(values), 4),
        "strokes": len(values),
    }


def release_trace(rows, changes, events):
    """Keep the measured host and board clocks separate for the interactive chart."""
    strokes = []
    inputs = []
    held = False
    for t, mask in changes:
        if mask & 1 and not held:
            inputs.append([t, None])
        if not (mask & 1) and held:
            inputs[-1][1] = t
        held = bool(mask & 1)
    commands = yaw.vectors(events, "j")
    legs = yaw.segments(rows, "j")
    yaw.require(len(commands) == len(legs) == len(inputs), "stroke count")
    for (down, up), (control, on, off), (direction, first, total, last) in zip(
        inputs[1:], commands[1:], legs[1:], strict=True
    ):
        yaw.require(
            control == direction and down <= on <= first <= last and on <= up <= off,
            "edge order",
        )
        ref = max(0, first - 1)

        def travel(t, direction=direction, ref=ref):
            return round(1000 * direction * (rows[max(ref, t)].jp - rows[ref].jp), 5)

        strokes.append(
            [down, up, on, off, first, last, direction, travel(up), travel(off), total]
        )
    return strokes


def replay(exe, root, case):
    path = root / (case + ".json")
    if path.is_file():
        summary = json.loads(path.read_text(encoding="utf-8-sig"))
    else:
        summary = json.loads((root / "sessions.json").read_text(encoding="utf8"))[case]
    with gzip.open(root / (case + ".json.gz"), "rt", encoding="ascii") as f:
        events = json.load(f)
    result = compare(exe, root, case, sample=1)
    plant = summary["plant"]
    uart = plant["uart"]
    changes = uart["key_changes"]
    yaw.require(
        uart["baud"] == 115200
        and all(
            uart["request_to_delivery_ms"][code]["n"]
            for code in ("35", "36", "3C", "UV", "U?", "PE")
        ),
        case,
    )
    yaw.require(
        edge_metrics(changes, events) == uart["key_to_board_ms"], (case, "keys")
    )
    extra = uart.get("full_status_receipts", [])
    checks = summary["recording"]["linked"].get("receipt_checks", {})
    yaw.require(
        not checks.get("timeout")
        and checks.get("query", 0)
        == checks.get("status", 0) + checks.get("compact", 0),
        (case, "unmatched early queries", checks),
    )
    if case in ("joint45", "joint55", "endurance", "gap200"):
        reads = result["wheel_poll"]
        yaw.require(
            reads["losses"] >= 20 and reads["while_unconfirmed"] and reads["overlap"],
            (case, "wheel loss coverage", reads),
        )
    if case in ("endurance", "gap200"):
        # An independent end-to-end check: synthetic CAN drops, not the
        # desktop's own summary, predict exactly which IDs trigger a retry.
        diag = summary["recording"]["linked"]["wheel_rechecks"]
        lost = uart["wheel_poll"]["can_drops"]
        for code, field in (("36", "position_by_id"), ("3C", "status_by_id")):
            expected = [sum(d["code"] == code and d["id"] == i for d in lost)
                        for i in range(1,5)]
            yaw.require(diag[field] == expected,(case,field,diag,expected))
        yaw.require(diag["position_batches"] == sum(diag["position_by_id"])
                    and diag["status_reads"] == sum(diag["status_by_id"])
                    and diag["cycles"] == sum(d["code"] != "35" for d in lost),
                    (case,"recheck counters",diag))
    if case == "loss55" or "wheel_poll" in uart:
        yaw.require(
            checks["status"] == len(extra), (case, "unmatched full proofs", checks)
        )
        yaw.require(
            len(extra) >= 10 and uart["compact_receipts"] + len(extra) == result["uv"],
            ("ack count", case),
        )
        uv = {int(s[10:14], 16): t for t, s in events if s.startswith("UV")}
        polls = [t for t, s in events if s == "U?"]
        yaw.require(
            len(uv) == result["uv"] and len(set(a["seq"] for a in extra)) == len(extra),
            (case, "duplicate vector"),
        )
        for rec in extra:
            seq = rec["seq"]
            yaw.require(
                0 < rec["query_ms"] < rec["receipt_ms"] < 120
                and any(uv[seq] < t < uv[seq + 1] for t in polls),
                (case, rec),
            )
    else:
        yaw.require(not extra, (case, "unexpected loss"))
    uneven, inertia = bool(plant.get("uneven")), bool(plant.get("inertia"))
    rows = yaw.session(
        exe, events, sample=1, origin=0xFFFFEFFF, uneven=uneven, inertia=inertia
    )
    result["wheels"] = yaw.wheel_commands(
        events, rows, summary["seconds"], uneven, inertia, timed=True
    )
    result["at_key_up"] = {k: at_key_up(rows, changes, k) for k in "jkl"}
    trace = result["j_trace"] = release_trace(rows, changes, events)
    for idx, expected in (
        (7, result["at_key_up"]["j"]["strict"]),
        (8, result["axes"]["j"]["strict_at_release"]),
        (9, result["axes"]["j"]["strict"]),
    ):
        yaw.require(
            sum(row[idx] >= 8 for row in trace) == expected, (case, idx, "plot values")
        )
    yaw.require(result["all_seven_samples"] > 0, case)
    for i, k in enumerate("jkl"):
        a = result["axes"][k]
        up = result["at_key_up"][k]
        yaw.require(
            a["changes"] == a["requested"] == up["strokes"] == result["starts"][i] - 1,
            (case, k, a),
        )
        if k != "j" or summary["hold"] >= 0.45:
            yaw.require(a["strict"] == a["requested"], (case, k, a))
        if summary["hold"] >= 0.55 or case in ("joint45", "endurance"):
            yaw.require(up["strict"] == up["strokes"], (case, k, up))
    return result


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("exe", type=Path)
    ap.add_argument("directory", type=Path)
    ap.add_argument("--cases", nargs="+", choices=CASES + ("gap200",), default=CASES)
    ap.add_argument("--report", type=Path)
    args = ap.parse_args()
    report = {}
    for case in args.cases:
        r = report[case] = replay(args.exe, args.directory, case)
        j = r["axes"]["j"]
        print(
            case,
            "J key up / board release / braking / total",
            r["at_key_up"]["j"]["strict"],
            j["strict_at_release"],
            j["strict"],
            j["requested"],
            "wheel intervals",
            r["wheels"]["wheel_intervals"],
            flush=True,
        )
    if args.report:
        args.report.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
