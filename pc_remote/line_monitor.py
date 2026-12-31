"""Read-only manual runs. One origin per direction, including the braking tail."""
import math
import time

import drive
import heading_assist as ha
from ops_still import GroundWindow


def course(keys):
    """Unit (forward, left) vector for one of the eight manual translations."""
    if not keys or not keys <= ha.TRANSLATE:
        return None
    f, l, _ = drive.axes_from_actions(keys)
    if abs(f) + abs(l) != len(keys):
        return None
    norm = math.hypot(f, l)
    return f/norm, l/norm


def world_vector(unit, raw_mdeg):
    """Rotate into the OPS wire convention (forward, right), not the plot axes."""
    f, l = unit
    angle = math.radians(ha.angle(raw_mdeg) / 1000)
    c, s = math.cos(angle), math.sin(angle)
    return f*c - l*s, -f*s - l*c


def project(origin, vec, a):
    dx, dy = (a[3]-origin[0])/100., (a[4]-origin[1])/100.
    # Positive cross-track is left of the direction of travel.
    return dx*vec[0]+dy*vec[1], dx*vec[1]-dy*vec[0]


def name(keys):
    return ''.join(k for key,k in (('forward','W'),('back','S'),('left','A'),('right','D'))
                   if key in keys)


class Monitor:
    """Independent of output and of arm authority. Never refresh the keyboard lease."""
    def __init__(self):
        self.index = 0
        self.rest = GroundWindow(200)
        self.last_zero = None
        self.zero_age = None
        self.current = self.last = self.signature = None
        self.keys = frozenset()

    def clear(self):
        self.current = self.last = None

    def _finish(self, record, outcome):
        if self.current:
            d = dict(self.current, phase=outcome)
            self.last = d
            record('line_end', d)
            self.current = None

    def end(self, record):
        self._finish(record, '断开')
        self.keys = frozenset()

    def update(self, bridge, motors, actions, armed, record, mode, trim=0, *, anchor=None):
        reading = ha.feedback(bridge, time.monotonic())
        keys = frozenset(actions) if armed else frozenset()
        unit = course(keys)
        now = time.monotonic()
        if not reading:
            self._finish(record, '数据中断')
            self.keys, self.signature = keys, None
            self.last_zero = self.zero_age = None
            return
        segment, a = reading
        # learning=2 is held between qualifying three-second blocks. A final
        # fix in that state need not be the last update of the MCU estimator.
        # Warn with a margin. This estimate never renews or replaces authority.
        if a[14]==2:
            self.last_zero = a[1]
            self.zero_age = 0.
        elif self.last_zero is not None:
            self.zero_age = ((a[1]-self.last_zero) & 0xffffffff) / 1000.
        if self.current and (self.segment != segment or not armed or (keys and keys != self.keys)):
            self._finish(record, '数据中断' if self.segment != segment else '已锁定' if not armed else '换向')
        if unit and keys != self.keys:
            # A new pose may arrive between the control tick and this read.
            # Keep the exact control origin and score the latest observation.
            start = a
            if anchor is not None:
                source, start = anchor
                if source != segment or ((a[1]-start[1]) & 0xffffffff) >= 0x80000000:
                    self.keys = keys
                    self.signature = None
                    return
            self.index += 1
            self.segment = segment
            self.release = None
            self.last = None
            self.current = dict(run=self.index, keys=name(keys), origin=start[3:5],
                                vector=world_vector(unit, start[5]), raw=start[5], heading=start[6],
                                seq0=start[2], tick0=start[1], peak=0., phase='行驶', peak_yaw=0.,
                                launch_still=start[14] == 2 and all(m.rpm == 0 for m in motors.values()))
        elif keys and not unit:
            self.last = None
        self.keys = keys
        d = self.current
        if d:
            if not keys and self.release is None:
                self.release = now
                self.rest.clear()
                d['phase'] = '制动'
            along,cross = project(d['origin'], d['vector'], a)
            yaw = ha.angle(a[6]-d['heading']) / 1000.
            d.update(along=round(along,3), cross=round(cross,3), yaw=yaw, end=a[3:5],
                     peak=round(max(abs(cross),d['peak']),3), peak_yaw=max(abs(yaw),d['peak_yaw']),
                     seq=a[2], tick=a[1])
            if self.release is None:
                d.update(mode=mode,trim=trim)
            elif 'at_release' not in d:
                d.update(at_release=(d['along'],d['cross'],d['yaw']))
        key = (segment,a[1],a[2],keys,armed,mode,trim)
        if key != self.signature:
            self.signature = key
            # Capture independently time-stamped motor data, not repeated GUI ticks.
            pos = []
            for mid in (1,2,3,4):
                m = motors[mid]
                speed = next((s for s in reversed(m.recent_speed) if type(s[2]) is int),None)
                pos.append((mid,m.position_sample,speed,m.target_rpm))
            record('line_sample',dict(row=a, breaks=segment[0], actions=sorted(keys), armed=armed,
                   motors=pos, line=dict(d) if d else None, mode=mode,trim=trim))
        if d and self.release is not None:
            after = self.release
            self.rest.add(a)
            if (now-after >= .50 and self.rest.still() and set(motors)=={1,2,3,4}
                    and bridge.encoder_link.observed_still_mask(after) == 15
                    and all(m.rpm == 0 and m.target_rpm == 0 and m.speed_at and
                            after < m.speed_at <= now and now-m.speed_at < .24 and
                            all(pair and pair[0] > after for pair in m.position_pair) and
                            .05<=m.position_pair[1][0]-m.position_pair[0][0]<.36 and
                            0<=now-m.position_pair[1][0]<.36 and
                            abs(m.position_pair[0][1]-m.position_pair[1][1]) <= 48
                            for m in motors.values())):
                self._finish(record,'停稳')
            elif now-after >= 2.5:
                self._finish(record,'未确认停稳')

    def overlay(self):
        d = self.current or self.last
        if not d or d['phase'] == '数据中断':
            return None
        return (d['keys'], d['phase'], *d['origin'], *d['vector'], d['along'],
                d['cross'], d['yaw'], d['peak'], d.get('mode',''), d.get('trim',0), *d['end'],
                d['raw'],d['heading'],d['tick0'])
