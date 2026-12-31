"""OPS50 + EN1 control for both the keyboard and a bounded race segment.

The parent policies remain reproducible baselines for archived measurements.
All units and signs below are in the travel frame, before motor reversal.
"""
import math

from line_assist import ZERO, clamp, dead
from manual_line import ManualLine


class PrecisionLine(ManualLine):
    AXIAL_FEED = .95
    CROSSING_S = .12

    def telemetry(self):
        state = super().telemetry()
        if self.race_active or self.manual_active:
            state['algorithm'] = 'ops-wheel-precision-v2'
        return state

    def _remember(self, now, base, output):
        # This hook also sees held commands in the 36 ms coalescing interval.
        # Lower caps and zero take effect now, including on the auxiliary pair.
        if self.race_active and self.braking and self.unit:
            cap = self.traction.bound(round(self.limit))
            # A common braking reduction is not differential wheel travel.
            base = {w: clamp(v, cap) for w, v in base.items()}
            prior = self.held_out or ZERO
            step = 2 if self._axial() else 4 if not self.unit[0] else cap
            output = {w: clamp(v, min(cap, abs(prior[w]) + step)) for w, v in output.items()}
            self.held_out = output.copy()
        return super()._remember(now, base, output)

    def _allow_hold(self, dt):
        # Skip at most one hold when a fresh OPS fix shows fast departure.
        # A duplicate, a return towards the line or small trim stays coalesced.
        return not (dt and not self.unit[0] and abs(self.cross_mm) > 2
                    and abs(self.side_rate) > 16 and self.cross_mm * self.side_rate > 0
                    and self.cross_trim * self.cross_mm > 0
                    and abs(self.cross_applied - self.cross_trim) >= 4)

    def _observe_settling(self, elapsed, ds, dc, dp, dq):
        super()._observe_settling(elapsed, ds, dc, dp, dq)
        # Called only on a fresh, coherent lateral encoder sweep. During
        # braking a loaded wheel pair can regain contact. Relearn only when
        # the old correction conflicts with the measured error or velocity.
        if (not self.braking or self.limit < 14 or abs(self.error) >= 1.5
                or not .34 <= elapsed <= .60 or min(dp, dq, ds) < 10):
            return
        a, b = (ds - dc) / dp, (ds + dc) / dq
        if .20 < min(a, b) and max(a, b) < 1.65:
            observed = clamp((b - a) / max(a, b), .85)
            if abs(observed - self.grip) > .15 and (
                    self.grip * self.cross_mm < 0 or self.grip * self.side_rate < 0):
                self.grip += .65 * (observed - self.grip)

    def _crossing(self, correction, speed):
        # Prediction can only remove a differential. It never authorizes travel.
        return (abs(speed) > 16 and correction * speed < 0
                and (self.cross_mm + self.CROSSING_S * speed) * correction < 0)

    def _pair_feed(self, rate, err, normal_rate):
        feed = super()._pair_feed(rate, err, normal_rate)
        # The first coherent pair window may take 400 ms. While departing,
        # use the observed normal/forward velocity ratio to reduce one pair.
        if (self.along < 45 and abs(self.cross_mm) > 1. and abs(normal_rate) > 5
                and self.cross_mm * normal_rate > 0 and self.velocity > 18
                and feed * self.cross_mm >= 0):
            fraction = 2 * abs(normal_rate) / (self.velocity + abs(normal_rate))
            feed = math.copysign(max(abs(feed), min(.44, .66 * fraction) * rate), self.cross_mm)
        if self._crossing(feed, normal_rate):
            return 0.
        if self.braking and feed * err < 0 and abs(err) > 1.4 and err * (err + .30 * normal_rate) >= 0:
            return 0.
        return feed

    def _response(self, lateral, diag):
        axial = self._axial()
        # Avoid chasing small fluctuations while the loaded pair is changing.
        loaded = lateral and not self.braking and not self.manual_active and abs(self.grip) >= .12
        width = .60 if loaded else .50 if axial else .45
        speed = self.side_rate if lateral else self.cross_rate
        if axial:
            speed = .70 * self.side_rate + .30 * self.cross_rate
        # Hysteresis avoids chatter on the otherwise idle diagonal. The
        # existing zero-speed and neutral-time reversal interlock still applies.
        return (dead(self.cross_mm, width), speed, .62 if self.cross_trim else .90,
                .70 if loaded else .55)

    def _advance_race(self, dt, rate):
        if (not self.unit[0] and self.along >= 45 and self.cross_trim * self.side_rate < 0
                and self._crossing(self.grip, self.side_rate)):
            self.cross_trim = 0
            self.integral = 0.
            self.grip *= .25
        super()._advance_race(dt, rate)
