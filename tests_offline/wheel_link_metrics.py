"""Offline analysis of commanded wheel intervals and historical encoder response."""

import itertools
import math
from statistics import mean

from verify import RECHECK, read, require


def history_wheels(name):
    captures = read(name)
    records = []
    for motor in range(1, 5):
        tx = []
        rx = []
        for ts, kind, pay in captures["events"]:
            if kind == "tx_write":
                for s in pay["ascii"].split():
                    if s.startswith(f"T00000{motor}00") and s[10:12] in ("F6", "FE"):
                        v = int(s[14:18], 16) if s[10:12] == "F6" else 0
                        if not tx or tx[-1][1] != v:
                            tx.append((ts, v))
            elif kind == "rx_line" and pay["line"].startswith(f"T00000{motor}00535"):
                rx.append((ts, int(pay["line"][14:18], 16)))
        first = next(ts for ts, v in tx if v > 0)
        ts0 = next(ts for ts, v in tx if ts > first and not v)
        records.append(
            (
                [
                    (round(1000 * (ts - first)), v)
                    for ts, v in tx
                    if ts >= first and ts <= ts0
                ],
                [
                    (round(1000 * (ts - first)), v)
                    for ts, v in rx
                    if first <= ts <= ts0 + 0.75
                ],
            )
        )
    return records


def wheel_ramp(tx, accel, decel):
    r = [0.0]
    vel = 0
    for (start, v), (end, _) in itertools.pairwise([*tx, (tx[-1][0] + 800, 0)]):
        sign = 1 if v >= vel else -1
        step = (accel if sign == 1 else decel) / 1000
        n = min(end - start, math.ceil(abs(v - vel) / step))
        if n:
            r.extend(vel + sign * (i + 1) * step for i in range(n - 1))
            vel = v if abs(v - vel) <= n * step else vel + sign * n * step
            r.append(vel)
        if n < end - start:
            r.extend([v] * (end - start - n))
    return r


def fit_speeds(exe, session, recorded, stopped):
    """Fit effective ramp and delay on three forwards. Validate on three reverses."""
    sets = [s for tag in RECHECK[::2] for s in history_wheels(tag)]
    val = [s for tag in RECHECK[1::2] for s in history_wheels(tag)]

    def errs(a, b, l, data):
        return [
            est[max(0, t - l)] - v
            for tx, rx in data
            for est in (wheel_ramp(tx, a, b),)
            for t, v in rx
        ]

    def rms(es):
        return math.sqrt(sum(x * x for x in es) / len(es))

    def grid(a, b):
        data = [(wheel_ramp(tx, a, b), rx) for tx, rx in sets]
        return min(
            (rms([s[max(0, t - l)] - v for s, rx in data for t, v in rx]), a, b, l)
            for l in range(0, 181, 5)
        )

    best = min(grid(a, b) for a in range(40, 146, 5) for b in range(55, 166, 5))
    train, a, b, lag = best
    require((a, b, lag) == (55, 90, 90), ("fixture rates no longer match", best))
    held = rms(errs(a, b, lag, val))
    base = rms(errs(120, 120, 0, val))
    results = {}
    for name in RECHECK:
        ev = recorded(name)
        rows = session(exe, ev, lag=12, sample=1, inertia=True)
        e = []
        counts = []
        for i, (_, rx) in enumerate(history_wheels(name), 1):
            first = next(
                x
                for x, s in ev
                if s.startswith(f"T00000{i}007F6") and int(s[14:18], 16)
            )
            e.extend(abs(getattr(rows[first + ts], f"w{i}")) - v for ts, v in rx)
            counts.append(abs(getattr(rows[-1], f"p{i}")))
        actual = mean(map(abs, read(name)["actual"]["deltaW"]))
        mismatch = 100 * (mean(counts) - actual) / actual
        require(
            rms(e) < 2.5 and abs(mismatch) < 4 and stopped(rows[-1]),
            (name, mismatch, rms(e)),
        )
        results[name] = {
            "rpm_samples": len(e),
            "feedback_rmse_rpm": round(rms(e), 3),
            "mean_counts_measured": actual,
            "mean_counts_model": mean(counts),
            "count_delta_pct": round(mismatch, 3),
        }
    return {
        "accel_rpm_s": a,
        "decel_rpm_s": b,
        "effective_delay_ms": lag,
        "forward_fit_rmse_rpm": round(train, 4),
        "reverse_held_out_rmse_rpm": round(held, 4),
        "reverse_baseline_rmse_rpm": round(base, 4),
        "records": results,
    }


def wheel_commands(events, rows, seconds, uneven=False, inertia=False, *, timed=False):
    """Cross-check each complete key interval against every wheel request.

    The first 600 ms are warmup. Offset metrics are relative to the nominal
    schedule and include startup jitter. They are not measured key latencies.
    Expected signs use CAN 1..4 (LR, LF, RF, RR) with right-side inversion.
    Each key window must be contiguous, including short final windows.
    """
    periods, hold = (3200, 2200) if uneven else (1650, 1430)
    count = 72 if inertia else math.ceil(seconds * 1000 / periods)
    step = rows[1].ms - rows[0].ms
    require(step > 0 and all(r.ms == i * step for i, r in enumerate(rows)), "wheel time grid")
    partial = []
    if timed and inertia:
        # The Tk bench never starts a partial 1430 ms inertia leg.
        loops, tail = divmod(round(seconds * 1000), 68400)
        starts_in_loop = [1650 * i for i in range(18)] + [29700 + 2150 * i for i in range(18)]
        count = loops * 36 + sum(t + hold <= tail for t in starts_in_loop)
    groups = {}
    signs = ("++--", "--++", "+--+", "-++-", "++++", "----")
    starts = []
    stops = []
    first_motion = []
    residual = []
    lower = []
    upper = []
    for mid in range(1, 5):
        runs = []
        value = 0
        for t, msg in events:
            if not msg.startswith("T") or int(msg[1:9], 16) >> 8 != mid:
                continue
            old = value
            value = (
                int(msg[14:18], 16) * (-1 if msg[12:14] == "01" else 1)
                if msg[10:12] == "F6"
                else 0
            )
            require(old * value >= 0, (mid, t, "direction changed without zero"))
            if value:
                if not old:
                    runs.append([t, 0, value, 0])
                runs[-1][3] = max(runs[-1][3], abs(value))
            elif old:
                runs[-1][1] = t
        require(not value and len(runs) == count, (mid, "stop count", len(runs), count))
        for launch, (start, stop, v, peak) in enumerate(runs):
            planned = 600 + launch * periods
            rest = periods - hold
            if inertia:
                index = launch % 36
                planned = (
                    600
                    + 68400 * (launch // 36)
                    + (1650 * index if index < 18 else 29700 + 2150 * (index - 18))
                )
                rest = 0 if launch == 0 else 220 if 1 <= index <= 18 else 720
            release = min(planned + hold, 600 + seconds * 1000)
            sign = 1 if v > 0 else -1
            require(
                ("+" if v > 0 else "-") == signs[launch % 6][mid - 1], (launch, mid, v)
            )
            starts.append(start - planned)
            stops.append(stop - release)
            limit = 20 + 10 * ((launch // 6) % 3)
            upper.append(peak - limit)
            # A timed trace may finish while still ramping. Check direction,
            # stop, continuity and speed ceiling for these windows too.
            if timed and release < planned + hold:
                require(launch == count - 1, (launch, "premature truncation"))
                partial.append([mid, stop - start, peak])
            else:
                lower.append(limit - peak)
            first = rows[(start + step - 1) // step : (stop + step - 1) // step]
            response = [getattr(p, f"w{mid}") * sign for p in first]
            if min(response) < 0:
                residual.append((mid, launch, min(response)))
            # A delayed report in the first 90 ms still describes the
            # preceding input. Do not count it as an early new start.
            cutoff = start + (90 if inertia else 0)
            i = next(
                (
                    j
                    for j, speed in enumerate(response)
                    if speed > 0 and first[j].ms > cutoff
                ),
                None,
            )
            require(
                i is not None and min(response[i:]) > 0,
                (launch, mid, "interruption during key"),
            )
            first_motion.append(first[i].ms - start)
            profile = groups.setdefault(
                str(rest),
                {
                    "intervals": 0,
                    "coasting": 0,
                    "peak_old_sign_rpm": 0,
                    "max_until_current_sign_ms": 0,
                    "max_until_straight_ms": 0,
                },
            )
            profile["intervals"] += 1
            profile["coasting"] += min(response) < 0
            profile["peak_old_sign_rpm"] = max(
                profile["peak_old_sign_rpm"], -min(response)
            )
            profile["max_until_current_sign_ms"] = max(
                profile["max_until_current_sign_ms"], first[i].ms - start
            )
            if launch % 6 in (0, 1):
                profile["max_until_straight_ms"] = max(
                    profile["max_until_straight_ms"], first[i].ms - start
                )
    require(
        0 <= min(starts)
        and max(starts) < 220
        and -10 <= min(stops)
        and max(stops) < 110
        and max(upper) <= 0
        and max(lower) <= 1,
        (starts, stops, upper),
    )
    if inertia:
        require(not groups["720"]["coasting"] and groups["220"]["coasting"], groups)
    return {
        **({"partial_last_intervals_id_ms_peak": partial} if timed else {}),
        "by_nominal_rest_ms": groups,
        "windows": count,
        "wheel_intervals": count * 4,
        "start_offset_from_nominal_ms": [min(starts), max(starts)],
        "stop_offset_from_nominal_ms": [min(stops), max(stops)],
        "longest_wait_for_requested_sign_ms": max(first_motion),
        "initial_coast_events": len(residual),
        "worst_coast_rpm": max([-x[2] for x in residual] + [0]),
        "shortfall": max(lower),
        "over": max(upper),
    }
