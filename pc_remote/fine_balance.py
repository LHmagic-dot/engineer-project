"""Limit the first 10 -> 11 RPM step on this chassis. No actuator or timer.

Calibrated with 12 RPM, straight, stationary EN1 starts, acceleration 10.
Only the existing keyboard scan can produce a request. Every return value
is at most the standard planner's output in that direction.
"""

from math import isfinite
from drive import WHEEL_ID, DriveConfig
from wheel_sync import WheelSync


class FineMemory:
    """Two completed and independently settled EN1 approaches per direction.

    Values are bounded delays (s) of a one-RPM step, never stored on disk.
    A previous delay is partially credited only for estimating a bias. There
    is no integrating controller and no write to the speed planner.
    """

    def __init__(self):
        self.samples = {}
        self.pending = None

    def release(self, launch, now):
        self.pending = None
        if (launch is None or not launch.origin or launch.edge is None or launch.held
                or launch.previous != 11 or not 0 <= now - launch.last < .045
                or not .75 <= now - launch.started <= .855):
            return False
        self.pending = now, launch
        return True

    def collect(self, now, motors, still):
        if self.pending is None:
            return False
        at, launch = self.pending
        if not 0 <= now - at < 1.8:
            self.pending = None
            return False
        if not still or now - at < .55 or set(motors) != {1,2,3,4}:
            return False
        counts, stamps = {}, []
        for w, i in WHEEL_ID.items():
            m = motors[i]
            a, b = m.position_pair
            z1, z2 = m.zero_pair
            if (m.rpm != 0 or m.target_rpm or m.zero_resends or m.finish_after is not None
                    or z1 is None or z2 is None or not at < z1 or not .05 <= z2 - z1 < .18
                    or not 0 <= now - z2 < .15 or not a or not b or a[0] < at + .24
                    or not .1 <= b[0] - a[0] < .30 or not 0 <= now - b[0] < .245
                    or abs(a[1] - b[1]) > 32):
                return False
            stamps.append(b[0])
            counts[w] = (b[1] - launch.origin[w]) * (launch.sign if i < 3 else -launch.sign)
        if max(stamps) - min(stamps) > .035:
            return False
        self.pending = None
        return self.observe(launch.sign, now, counts, launch.spent)

    def observe(self, sign, now, progress, spent):
        if (
            sign not in (-1, 1) or not isfinite(now)
            or set(progress) != set(WHEEL_ID) or set(spent) != set(WHEEL_ID)
            or any(type(v) is not int or not 5750 <= v <= 7250 for v in progress.values())
            or max(progress.values()) - min(progress.values()) > 240
            or any(not 0 <= v <= .115 for v in spent.values())
        ):
            self.samples.pop(sign, None)
            return False
        if sign in self.samples and not 0 < now - self.samples[sign][-1][0] <= 150:
            del self.samples[sign]
        # Only credit actual dwell, capped to the intended trim. The
        # 0.75 factor damps the estimate if the brake absorbs part of it.
        raw = {k: progress[k] + min(.060, spent[k]) * .75 * (65536 / 60)
               for k in WHEEL_ID}
        tail = min(raw.values())
        record = (now, {w: v - tail for w, v in raw.items()})
        self.samples[sign] = self.samples.get(sign, [])[-1:] + [record]
        return True

    def trim(self, sign, now):
        records = self.samples.get(sign, [])
        if len(records) != 2 or not all(0 <= now - at <= 150 for at, _ in records):
            return {}
        # The measured 56..82 count pairs did not reproduce their leader.
        # Require two substantial spans with the same leading and trailing
        # wheels, allowing one scan of uncertainty on either end. This is
        # measured on settled encoders, never a rank of moving UART replies.
        a, b = (x for _, x in records)
        top_a, top_b = max(a.values()), max(b.values())
        if (min(top_a, top_b) < 96
                or not any(top_a-a[w] <= 24 and top_b-b[w] <= 24 for w in WHEEL_ID)
                or not any(max(a[w], b[w]) <= 24 for w in WHEEL_ID)):
            return {}
        result = {}
        for w in WHEEL_ID:
            lead = min(a[w], b[w])
            # The last wheel may itself be an outlier. A wheel below
            # midspan in either stop should not be slowed as its peer.
            ahead = 2*a[w] >= top_a and 2*b[w] >= top_b
            result[w] = min(.060, .85 * (lead - 12) * 60 / 65536) if ahead else 0
        return result


class FineBalance:
    """One EN1 launch. Release and every fault/gear transition bypass this code."""

    def __init__(self, now, actions, motors, history):
        batch = WheelSync._batch(motors, now) if set(motors) == {1, 2, 3, 4} else None
        self.origin = {w: p for w, (_, p) in batch.items()} if batch else None
        self.started = self.last = now
        self.keys = frozenset(actions)
        self.sign = 1 if self.keys == {"forward"} else -1
        self.delay = history.trim(self.sign, now)
        self.spent = dict.fromkeys(WHEEL_ID, 0.)
        self.held = set()
        self.scans = self.previous = 0
        self.edge = None

    def cancel(self, base):
        self.origin = None
        self.held.clear()
        return base

    def _wheels(self, now, motors):
        for w, mid in WHEEL_ID.items():
            m = motors[mid]
            s = self.sign if w[0] == "L" else -self.sign
            if (m.finish_after is not None or m.zero_resends or m.speed_at is None
                    or not 0 <= now - m.speed_at < .15 or m.rpm is None
                    or not 5 <= m.rpm * s <= 15
                    or m.target_rpm != s * (10 if self.edge is None or w in self.held else 11)):
                return False
        return True

    def _measure(self, now, motors):
        # Check two real sweeps. Their order within a sweep is *not* an
        # estimate of the final leading wheel. The drive can coast unequally.
        first, last, distance = [], [], []
        for w, mid in WHEEL_ID.items():
            a, b = motors[mid].position_pair
            if not a or not b or not .145 <= b[0] - a[0] <= .255:
                return False
            if not self.started + .47 <= b[0] or not 0 <= now - b[0] <= .135:
                return False
            sign = self.sign if w[0] == "L" else -self.sign
            count = (b[1] - self.origin[w]) * sign
            if not 220 <= count <= 3550 or not 220 <= (b[1] - a[1]) * sign <= 2950:
                return False
            first.append(a[0])
            last.append(b[0])
            distance.append(count)
        return (max(first) - min(first) <= .025 and max(last) - min(last) <= .025
                and max(distance) - min(distance) <= 340)

    def apply(self, now, actions, cfg, requested, base, motors):
        if self.origin is None:
            return base
        if (
            not isfinite(now) or not 0 <= now - self.last < .045
            or actions != self.keys or self.keys not in ({"forward"}, {"back"})
            or cfg.acc != 10 or cfg.reverse != DriveConfig().reverse
            or set(motors) != {1, 2, 3, 4}
            or set(base) != set(requested) or set(base) != set(WHEEL_ID)
            or set(requested.values()) != {12 * self.sign} or len(set(base.values())) != 1
        ):
            return self.cancel(base)
        elapsed, self.last = now - self.last, now
        level = base["LF"] * self.sign
        previous, self.previous = self.previous, level
        if not previous <= level <= 11:
            return self.cancel(base)
        if level < 11:
            return base
        if self.edge is not None and not self.held:
            return base
        if not self._wheels(now, motors):
            return self.cancel(base)
        if self.edge is None:
            if previous != 10 or not .57 <= now - self.started <= .65:
                return self.cancel(base)
            self.edge = now
            if not self._measure(now, motors):
                # A partial sweep cannot authorize a correction. The final
                # stop, if independently proved, can still be observed.
                self.delay = {}
                return base
        for w in self.held:
            self.spent[w] += elapsed
        self.held = {w for w, seconds in self.delay.items()
                     if self.scans < 3 and now - self.edge < seconds}
        self.scans += 1
        if not self.held:
            return base
        return {w: 10 * self.sign if w in self.held else v for w, v in base.items()}
