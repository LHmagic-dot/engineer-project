"""Compare held time and neutral time during repeated, synchronized EN1 reversals.

Stress the same host client and C plant as verify_joint_timing. The user's
nominal key release, the board release and the end of braking are separate.
The held key never changes the previous command after the release edge.
"""

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from verify_joint_timing import summary, wire, yaw

# Equal-period comparisons are deliberate: longer pauses trade against the
# required time holding J. They are not a way of increasing the rate.
CASES = (
    (350, 75),
    (350, 200),
    (400, 75),
    (400, 200),
    (450, 75),
    (450, 125),
    (450, 150),
    (450, 175),
    (450, 200),
    (500, 125),
    (525, 75),
    (550, 75),
)


def study(exe, phases=39):
    results = []
    for hold, neutral in CASES:
        runs = [
            wire(exe, hold, p, adverse=True, neutral=neutral) for p in range(phases)
        ]
        score = summary(runs)
        for k in "jkl":
            visits = [r["key_up"][k] for r in runs]
            target = score[k]
            target.update(
                strict_at_key_up=sum(v["strict"] for v in visits),
                min_at_key_up=min(v["minimum"] for v in visits),
            )
            yaw.require(
                sum(v["n"] for v in visits) == target["changes"] == 8 * phases,
                (hold, neutral, k, "count"),
            )
            yaw.require(
                target["strict_at_key_up"]
                <= target["strict_at_release"]
                <= target["strict"],
                (hold, neutral, k, target),
            )
        result = dict(
            hold_ms=hold, neutral_ms=neutral, cycle_ms=hold + neutral, **score
        )
        results.append(result)
        j = score["j"]
        if hold + neutral >= 625:
            yaw.require(
                all(score[k]["strict_at_key_up"] == score[k]["changes"] for k in "jkl"),
                (hold, neutral, "insufficient motion by key release", score),
            )
        print(
            hold,
            neutral,
            "ms, J by key / MCU / braking / total",
            j["strict_at_key_up"],
            j["strict_at_release"],
            j["strict"],
            j["changes"],
            "min by key",
            j["min_at_key_up"],
            flush=True,
        )
    return results


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("fixture", type=Path)
    ap.add_argument("--report", type=Path)
    args = ap.parse_args()
    runs = study(args.fixture.resolve(strict=True))
    if args.report:
        args.report.write_text(
            json.dumps(runs, indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )
