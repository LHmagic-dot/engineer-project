"""Bounded heading trim for one manual translation. No output without a wheel plan."""
import drive
from ops_display import cadence

# Signs in chassis coordinates, before drive.motor_targets applies mounting reversals.
TURN = {'LF': -1, 'RF': 1, 'LR': -1, 'RR': 1}
TRANSLATE = frozenset(('forward', 'back', 'left', 'right'))
FAULTS = frozenset(('航向不可用', '轮速反馈延迟', '轮组配置变化', '数据中断', '时序异常',
                    '偏角过大', '航向跳变'))
MAX_AGE_MS = 230
MAX_BIAS_UDPS = 90000  # Firmware requires stationary encoders for the extended range.
MAX_ERROR = 6.0
MAX_TRIM = 6  # peak reduction per affected wheel, effective yaw authority is half
START_DELAY = .22


def angle(a):
    return (a + 180000) % 360000 - 180000


def feedback(bridge, now):
    sample = pose_sample(bridge, now)
    return sample[:2] if sample is not None else None


def pose_sample(bridge, now):
    """Return segment, pose and conservative age in seconds from one link read."""
    fast = getattr(bridge, 'ops50', False)
    if not (fast or getattr(bridge, 'ops_v2', False)) or not bridge.alive:
        return None
    breaks, sample = bridge.ops_link.read()
    if sample is None:
        return None
    sent, a = sample
    age = ((a[0] - a[1]) & 0xffffffff) + 1000 * (now - sent)
    if now < sent or age >= (185 if fast else MAX_AGE_MS) or not (a[12] and a[13]):
        return None
    if abs(a[7]) > MAX_BIAS_UDPS or a[14] == 1:
        return None
    return (breaks, a[15], a[17:]), a, age*.001


def calibrated(cfg):
    return (cfg.acc == 10 and cfg.reverse == drive.DriveConfig().reverse
            and not cfg.strafe_swap and cfg.max_rpm <= 120)


class HeadingAssist:
    KP = 3.0    # opposing-pair RPM / degree
    KD = .38    # opposing-pair RPM / (degree / second)

    def __init__(self):
        self.reset()

    def reset(self):
        self.key = self.reason = self.ref = self.previous = None
        self.error = self.rate = 0.0
        self.trim = self.applied = 0
        self.origin = None
        self.cross_mm = self.cross_trim = self.cross_applied = self.cross_count = 0
        self.cross_allowed = False

    def _drop(self, reason, speeds):
        # A later good packet must never acquire a reference mid-maneuver.
        self.reason = reason
        self.cross_trim = self.cross_applied = 0
        self.trim = self.applied = 0
        return speeds

    def status(self):
        if self.reason:
            return 'OPS 监测 · ' + self.reason
        if self.ref is None:
            return '待起步'
        extra = f'  纵偏 {self.cross_mm:+.1f} mm  限减 {self.cross_applied:d} RPM' if self.cross_allowed else ''
        return f'保持 {self.error:+.2f}°  差速 {self.applied:+d}' + extra

    def apply(self, now, active, cfg, requested, speeds, bridge, stopped, *, wheels_fresh=True):
        """Called only with the operator armed and all original interlocks satisfied."""
        if self.reason:
            return speeds
        if not wheels_fresh:
            return self._drop('轮速反馈延迟', speeds)
        if len(active) != 1 or not active <= TRANSLATE:
            return self._drop('转向或组合键', speeds)
        if not calibrated(cfg):
            return self._drop('轮组配置变化', speeds)
        reading = feedback(bridge, now)
        if reading is None:
            return self._drop('航向不可用', speeds)
        segment, a = reading
        key = (frozenset(active), tuple(requested[w] for w in drive.WHEELS))
        if self.ref is None:
            if not stopped or a[14] != 2:
                return self._drop('待四轮静止', speeds)
            self.ref = a[6]
            self.origin = a[3:5]
            # Only apply a low-speed correction in the measured orientation.
            # World X was positive in a forward run. Do not assume a heading
            # convention for arbitrary rotations or use this for station arrival.
            self.cross_allowed = (getattr(bridge, 'ops50', False) and active <= {'left','right'}
                and abs(angle(a[5])) <= 3000 and not cfg.strafe_swap
                and not cfg.strafe_a_pct and not cfg.strafe_d_pct
                and len(set(map(abs, requested.values()))) == 1
                and 8 <= abs(requested['LF']) <= 12)
            self.previous = a
            self.key, self.segment, self.started = key, segment, now
            self.last_new = now
        if key != self.key:
            return self._drop('指令改变', speeds)
        if segment != self.segment:
            return self._drop('数据中断', speeds)
        prev = self.previous
        step = (a[2] - prev[2]) & 0xffff
        dt = (a[1] - prev[1]) & 0xffffffff
        if (now - self.last_new >= .25 or ((a[16] - prev[16]) & 0xffffffff) != step
                or (step and not cadence(step, dt, getattr(bridge, 'ops50', False)))
                or (not step and (dt or a[6] != prev[6]))):
            return self._drop('时序异常', speeds)
        self.error = angle(self.ref - a[6]) / 1000.0
        if abs(self.error) > MAX_ERROR:
            return self._drop('偏角过大', speeds)
        ready = (now - self.started >= START_DELAY and
                 all(speeds[w] * requested[w] > 0 for w in drive.WHEELS))
        cap = min(MAX_TRIM, min(map(abs, speeds.values())) * 15 // 100) if ready else 0
        if getattr(bridge, 'ops50', False):
            # Retain launch priority and avoid competing with individual wheel sync.
            if len(set(map(abs, speeds.values()))) != 1:
                cap = 0
            cap = min(cap, 2)
        if step:
            # Use measured sensor time. Duplicate polls do not advance the filter.
            delta = angle(a[6] - prev[6])
            if abs(delta) > 20 * dt:
                return self._drop('航向跳变', speeds)
            self.rate += dt / (180.0 + dt) * (delta / dt - self.rate)
            self.previous, self.last_new = a, now
            # Proportional trim with filtered rate damping. No integral wind-up.
            mag = max(0., self.KP * (abs(self.error) - .20)
                      - self.KD * self.rate * (-1 if self.error < 0 else 1))
            target = min(cap, round(mag)) if abs(self.error) >= .25 else 0
            if self.error < 0:
                target = -target
            if self.trim * self.error <= 0 or abs(self.error) < .16:
                self.trim = 0
            self.trim += max(-1, min(1, target - self.trim))
        self.applied = max(-cap, min(cap, self.trim))
        # For either sign, reduce only the opposing pair. This preserves every
        # wheel's direction and bounds each target by the existing launch plan.
        self.cross_applied = 0
        if self.cross_allowed:
            self.cross_mm = (a[3] - self.origin[0]) / 100
            along = (a[4] - self.origin[1]) * (-.01 if 'left' in active else .01)
            if abs(angle(a[5])) > 4000 or along < -1 or along > 45 or abs(self.cross_mm) > 38:
                self.cross_allowed = False
            elif step:
                # Two different MCU fixes must agree. Latch a common slowdown
                # for the rest of this strafe. Never steer with uncertain XY.
                if max(abs(a[i]-prev[i]) for i in (3,4)) > 100+8*dt:
                    self.cross_allowed = False
                elif along >= 1 and abs(self.cross_mm) >= max(1.2, .30*along):
                    self.cross_count += 1
                    if self.cross_count >= 2:
                        self.cross_trim = min(2,self.cross_trim+1)
                else:
                    self.cross_count = 0
        # A doubtful later fix cannot undo a slowdown. Wheel sync retains
        # its differential, yaw retains priority, and neutral is unconditional.
        if ready and self.cross_trim:
            self.cross_applied = min(self.cross_trim, min(map(abs,speeds.values()))//4)
            speeds = {w:rpm-(self.cross_applied if rpm>0 else -self.cross_applied)
                      for w,rpm in speeds.items()}
        return {w: rpm + TURN[w] * self.applied if rpm * TURN[w] * self.applied < 0 else rpm
                for w, rpm in speeds.items()}
