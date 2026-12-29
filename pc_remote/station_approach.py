"""Release-only wheel gate for the measured EN1 straight 12 RPM short approach.

This object has no transport or motion API. The caller owns the original
0.800 s maximum and must still check the operator, wheel and axis interlocks.
It is deliberately NOT used for ordinary manual jogging, lateral motion,
station identity or ground coordinates. One instance per stationary start.
"""

from math import isfinite


class FineApproach:
    # 0x36 motor counts. Use median brake time observed in the 0.70..0.80 s
    # unladen data. 12 counts/ms ~ 11 RPM during late ramp + stop command.
    TARGET = 6500
    MAX_TIME = 0.800
    COUNTS_PER_SECOND = 12000
    COAST = 0.120

    def __init__(self, start, sign, origin):
        if (
            not isfinite(start)
            or type(sign) is not int
            or sign not in (-1, 1)
            or len(origin) != 4
            or any(type(x) is not int for x in origin)
        ):
            raise ValueError(
                "expected time, signed W/S direction and four 0x36 positions"
            )
        self.sign = sign
        self.origin = tuple(origin)
        self.start = self.last = start
        self.reason = ""
        self.batch_at = None
        self.oldest = self.newest = None
        self.estimated = None
        self.distance = None

    def _stop(self, reason):
        self.reason = reason
        return True

    def release(self, now, samples):
        if self.reason:
            return True
        if not isfinite(now) or now < self.last:
            return self._stop("clock")
        self.last = now
        age = now - self.start
        if age >= self.MAX_TIME:
            return self._stop("limit")
        if age < 0.50:
            return False
        # Position packets span multiple key scans. Never combine a partially
        # refreshed set. Retain only one previously complete, still-fresh set.
        if (
            isinstance(samples, (list, tuple))
            and len(samples) == 4
            and all(isinstance(x, (list, tuple)) and len(x) == 2 for x in samples)
        ):
            times, values = zip(*samples)
            if (
                all(
                    type(t) in (float, int)
                    and isfinite(t)
                    and 0 <= now - t < 0.24
                    and t - self.start >= 0.49
                    for t in times
                )
                and max(times) - min(times) <= 0.035
                and all(type(x) is int for x in values)
                and (self.newest is None or min(times) > self.newest)
            ):
                delta = [
                    (x - y) * self.sign * (1 if i < 2 else -1)
                    for i, (x, y) in enumerate(zip(values, self.origin))
                ]
                if min(delta) <= 0 or max(delta) - min(delta) > 600:
                    return self._stop("spread")
                self.oldest, self.newest = min(times), max(times)
                self.batch_at = sum(times) / 4
                self.distance = sum(delta) / 4
        if self.oldest is None or now - self.oldest >= 0.24:
            return self._stop("unconfirmed") if age >= 0.735 else False
        self.estimated = self.distance + self.COUNTS_PER_SECOND * (
            now - self.batch_at + self.COAST
        )
        return self._stop("estimate") if self.estimated >= self.TARGET else False
