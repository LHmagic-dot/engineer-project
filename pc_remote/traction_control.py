"""Limit wheel spin when increasing encoder speed no longer advances the chassis.

No writer or timer. Inputs belong to one already-checked OPS50/EN1 maneuver.
The ratio is an observation, not a surface coefficient or physical slip proof.
"""
from collections import deque
import math

import drive

MM_PER_RPM_S = math.pi * 75 / 60.


class TractionLimit:
    WINDOW_MS = 140
    MIN_RPM = 19
    RELEASE = .73
    STRAFE_FLOOR = 62.
    STRAFE_TRIGGER = .39
    DIAGONAL_TRIGGER = .57

    def __init__(self):
        self.window = deque(maxlen=16)
        self.ratio = self.cap = None
        self.low_ms = self.good_ms = 0
        self.interventions = 0

    @staticmethod
    def _wheel_rates(motors, requested, cfg):
        targets = drive.motor_targets(requested,cfg)
        result = []
        for a,b in ((1,3),(2,4)):
            if not targets[a] and not targets[b]:
                result.append(None)
                continue
            v = tuple(motors[i].rpm*(1 if targets[i]>0 else -1) for i in (a,b))
            result.append((min(v),sum(v)*.5,motors[a].speed_at,motors[b].speed_at))
        return result

    def _estimate(self, tick, s, e, wheels, diagonal):
        self.window.append((tick,s,e,wheels))
        while len(self.window)>3 and ((tick-self.window[1][0])&0xffffffff)>=self.WINDOW_MS:
            self.window.popleft()
        if len(self.window)<3:
            return None
        stamp,old_s,old_e,old = self.window[0]
        span=(tick-stamp)&0xffffffff
        if not self.WINDOW_MS<=span<=310:
            return None
        gains=[]
        ds,dn=s-old_s,e-old_e
        for i,v in enumerate(wheels):
            if not v or not old[i] or v[2]<=old[i][2] or v[3]<=old[i][3]:
                continue
            rates=[p[3][i] for p in self.window]
            if min(r[0] for r in rates)<self.MIN_RPM:
                continue
            implied=MM_PER_RPM_S*span*.001*sum(r[1] for r in rates)/len(rates)
            observed=ds if diagonal else ds+(-dn if i==0 else dn)
            if diagonal:
                implied*=math.sqrt(.5)
            if implied>=9.:
                gains.append(observed/implied)
        return min(gains) if gains else None

    def update(self, *, tick, dt, s, e, unit, motors, requested, cfg, peak, braking):
        # Never open the throttle during braking or on a duplicate pose.
        if not unit[1] or braking or not dt:
            return
        diag=bool(unit[0])
        self.ratio=self._estimate(tick,s,e,self._wheel_rates(motors,requested,cfg),diag)
        if self.ratio is None or s<5:
            self.low_ms=self.good_ms=0
            return
        low = self.ratio < (self.DIAGONAL_TRIGGER if diag else self.STRAFE_TRIGGER)
        self.low_ms = self.low_ms + min(dt,60) if low else 0
        self.good_ms = self.good_ms + min(dt,60) if self.ratio>=(self.RELEASE if diag else .60) else 0
        if self.cap is None and self.low_ms>=80 and peak>=(22 if diag else 59):
            self.interventions+=1
            self.cap=float(peak)
        if self.cap is None:
            return
        # One bad interval cannot add wheel effort. Only sustained measured
        # ground progress can release the cap. Never drive below the normal
        # stop ramp or prolong a segment to compensate for missing distance.
        if low:
            # A strafe still needs the faster pair for cross-track control.
            # Limit the reduction, never force a wheel up to this floor.
            floor = 22. if diag else self.STRAFE_FLOOR
            self.cap=max(min(self.cap,floor),self.cap-min(6.,dt*.064))
        elif self.good_ms>=(120 if diag else 80):
            self.cap+=min(3.,dt*.044)
            if self.cap>=peak:
                self.cap=None

    def bound(self, peak):
        return min(peak,round(self.cap)) if self.cap is not None else peak
