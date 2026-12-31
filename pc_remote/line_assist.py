"""Bounded, per-key OPS line feedback for an already released EN1 drive.

This module owns neither a timer nor a writer. Neutral, expiry, stop and lock
remain the responsibility of the keyboard, EN1/OP2 guard and STM32. Distances
are referenced to a commanded line, never to a predefined destination.
"""
import math
from collections import deque

import drive
import heading_assist as ha
from line_monitor import course, project, world_vector
from ops_display import cadence
from wheel_sync import COUNTS_PER_RPM_S, WheelSync

LAT = {'LF':-1, 'RF':1, 'LR':1, 'RR':-1}
ZERO = dict.fromkeys(drive.WHEELS,0)


def clamp(x, cap):
    return max(-cap,min(cap,x))


def dead(x, width):
    return math.copysign(max(0.,abs(x)-width),x)


def quantize(old, demand, limit):
    """One integer step per fresh OPS fix, with hysteresis at the boundary."""
    val = clamp(demand,limit)
    return clamp(old + int(val>old+.57) - int(val<old-.57),limit)


def supported(cfg, active, requested):
    if (not course(active) or not ha.calibrated(cfg)
            or cfg.strafe_a_pct or cfg.strafe_d_pct):
        return False
    peak = max(map(abs,requested.values()))
    return (8<=peak<=12 and len(set(abs(x) for x in requested.values() if x))==1
            and drive.wheel_speeds(*drive.axes_from_actions(active),peak,cfg)==requested)


class LineAssist(ha.HeadingAssist):
    def reset(self):
        super().reset()
        self.input_id = None
        self.engaged = False
        self.line_fault = None
        self.along = self.cross_rate = self.integral = 0.
        self.windows = deque(maxlen=8)
        self.history = deque(maxlen=80)
        self.offset = {w:0. for w in drive.WHEELS}
        self.missing = ZERO.copy()
        self.risk = {w:(None,0) for w in drive.WHEELS}
        self.tracking = False
        self.phase = '待起步'
        self.pose_age = None
        self.anchor = None
        self.flat = 0
        self.ready_steps = 0
        self.last_aux = 0
        self.zero_since = -math.inf
        self.used = False
        self.rolling = False

    def status(self):
        if not self.engaged:
            return super().status()
        if self.line_fault:
            return self.line_fault
        return f'{self.phase}  偏线 {self.cross_mm:+.1f} mm  修正 {self.cross_applied:+d}  保向 {self.applied:+d} RPM'

    def telemetry(self):
        return dict(phase=self.phase, active=self.engaged, tracking=self.tracking,
                    along_mm=round(self.along,3),cross_mm=round(self.cross_mm,3),
                    normal_mm_s=round(self.cross_rate,3), pair_rpm=self.cross_applied,
                    yaw_rpm=self.applied, yaw_error=self.error, fault=self.line_fault, rolling_start=self.rolling)

    def _fault(self, reason):
        self.line_fault = self.reason = reason
        self.tracking = False
        self.phase = '保护'
        return ZERO.copy()

    def observe(self, batch, progress, step):
        # Called only for a new coherent four-wheel burst. Do not infer a
        # displacement from a spinning wheel. Watch for sustained disagreement.
        stamp = min(t for t,_ in batch.values())
        counts = sum(progress.values()) / len(progress)
        self.windows.append((stamp,counts,self.along,self.cross_mm))
        old = next((v for v in reversed(self.windows) if stamp-v[0]>=.54),None)
        if old is not None:
            dt = stamp-old[0]
            ds = self.along-old[2]
            dc = self.cross_mm-old[3]
            stuck = (dt<1.2 and counts-old[1]>3200 and
                     (math.hypot(ds,dc)<1.4 or ds < -3 or (ds<1 and abs(dc)>6)))
            self.flat = self.flat+1 if stuck else 0
            if self.flat>=2:
                self.line_fault='编码器与位移不符'

    def _remember(self, now, base, output):
        # Integrate ONLY the intentional OPS differential, never the corrective
        # encoder reduction itself. Sample the integral at each encoder's time.
        if self.history:
            dt = now-self.history[-1][0]
            for w in drive.WHEELS:
                self.offset[w] += self.missing[w]*dt*COUNTS_PER_RPM_S
        self.missing = {w:abs(base[w])-abs(output[w]) if base[w] else 0 for w in drive.WHEELS}
        self.history.append((now,self.offset.copy(),self.missing))
        return output

    def deficit(self, wheel, stamp):
        # A speed target takes time to reach the wheel. Use a small delay,
        # leaving the sync noise margin to absorb the residual timing error.
        stamp -= .080
        for t,base,rate in reversed(self.history):
            if t <= stamp:
                return base[wheel]+(stamp-t)*rate[wheel]*COUNTS_PER_RPM_S
        return 0.

    def _check_wheels(self, motors, peak):
        for w,mid in drive.WHEEL_ID.items():
            m = motors[mid]
            prev,count = self.risk[w]
            if m.speed_at != prev:
                count = count+1 if abs(m.rpm)>peak+5 else 0
                self.risk[w] = m.speed_at,count
            if abs(m.rpm)>2*peak+1 or count>=2:
                return False
        return True

    def _read(self, now, unit, bridge, *, max_mm_ms=.115, reading=None):
        if reading is None:
            reading = ha.pose_sample(bridge, now)
        if not reading:
            return self._fault('航向不可用')
        segment,a,self.pose_age = reading
        if self.ref is None:
            self.started = self.last_new = now
            self.ref = a[6]
            self.segment = segment
            self.previous = a
            self.anchor = (segment, a)
            self.origin = a[3:5]
            self.vector = world_vector(unit,a[5])
            self.unit = unit
            self.phase = '确认轮组'
        if self.segment!=segment:
            return self._fault('数据中断')
        old = self.previous
        step = (a[2]-old[2]) & 65535
        dt = (a[1]-old[1]) & 0xffffffff
        if (now-self.last_new>=.25 or ((a[16]-old[16]) & 0xffffffff)!=step
                or (step and not cadence(step,dt,True))
                or (not step and a[1:12]!=old[1:12])):
            return self._fault('时序异常')
        if step:
            turn = ha.angle(a[6]-old[6])
            distance = math.hypot(a[3]-old[3],a[4]-old[4])*.01
            if distance>1.5+max_mm_ms*dt:
                return self._fault('位置跳变')
            if abs(turn)>20*dt:
                return self._fault('航向跳变')
            self.error = ha.angle(self.ref-a[6])*.001
            if abs(self.error)>ha.MAX_ERROR:
                return self._fault('偏角过大')
            along,cross = project(self.origin,self.vector,a)
            self.cross_rate += dt/(190+dt)*(1000*(cross-self.cross_mm)/dt-self.cross_rate)
            self.rate += dt/(180+dt)*(turn/dt-self.rate)
            self.along,self.cross_mm = along,cross
            self.previous,self.last_new = a,now
        return dt

    def _advance(self, dt, peak, diagonal):
        # Project onto the normal to the target line. Positive error means
        # left of travel for every heading, independent of the web X/Y swap.
        lateral = not self.unit[0]
        cap = min(7,peak*3//5) if lateral else min(2,peak//4)
        err = dead(self.cross_mm,.55 if lateral else .65)
        kp,kd,ki = (.62,.22,.32) if lateral else (.56,.14,.12)
        rate = clamp(self.cross_rate,32.)
        bias = self.integral
        demand = kp*err + kd*rate + bias
        if err*demand<=0 or abs(demand)<cap:
            bias += ki*clamp(err,5)*dt*.001
        if err*bias<0:
            bias *= max(0.,1-dt/350.)
        self.integral = clamp(bias,cap*.70)
        # Two distinct observations of movement before steering. Do not kick
        # the opposite pair when error is already falling rapidly.
        if abs(self.cross_mm)<.55 and abs(rate)<2:
            demand = self.integral
        if diagonal and (self.along<10 or abs(self.cross_mm)<1.3):
            demand=0.
        self.ready_steps+=1
        self.cross_trim=quantize(self.cross_trim,demand if self.ready_steps>=2 else 0,cap)
        yaw = self.KP*dead(self.error,.16)-self.KD*clamp(self.rate,3)
        if abs(self.error)<.19 or yaw*self.error<=0:
            yaw=0.
        self.trim=quantize(self.trim,yaw,min(2,peak//5))

    def _mix(self, base, requested, now):
        # Cardinal: reduce only the pair that opposes the required correction.
        # Diagonal: normal motion is provided by the otherwise idle pair only,
        # with a separate low bound and neutral interval before polarity changes.
        f,l = self.unit
        diagonal = bool(f and l)
        delta = self.cross_trim
        if diagonal:
            if delta and self.last_aux*delta<0 and now-self.zero_since<.30:
                delta=0
            if delta:
                self.last_aux=delta
                self.zero_since=now
        self.applied,self.cross_applied=self.trim,delta
        out = {}
        for w,v in base.items():
            sign = 1 if l-f*LAT[w]>0 else -1
            normal = sign*delta
            yaw = ha.TURN[w]*self.trim
            if not requested[w]:
                out[w] = normal if diagonal else 0
                continue
            cut = (abs(normal) if not diagonal and normal*v<0 else 0)
            cut += abs(yaw) if yaw*v<0 else 0
            floor = min(abs(v),max(2,abs(requested[w])//4))
            out[w] = (1 if v>0 else -1)*max(floor,abs(v)-cut)
        self.used = out!=base
        return self._remember(now,base,out)

    def control(self, now, active, cfg, requested, planned, bridge, motors, sync, stopped):
        """DriveBinding has verified current EN1 and OPS authority on this tick."""
        if self.line_fault:
            return ZERO.copy()
        if (not getattr(bridge,'ops50',False) or not getattr(bridge,'encoder_v1',False)
                or not supported(cfg,active,requested)):
            return planned
        self.engaged = True
        if set(motors)!={1,2,3,4} or any(m.speed_at is None or m.rpm is None
                    or not 0<=now-m.speed_at<.24 for m in motors.values()):
            return self._fault('轮速反馈延迟')
        limit = max(map(abs,requested.values()))
        if not self._check_wheels(motors,limit):
            return self._fault('轮速异常')
        dt = self._read(now,course(active),bridge)
        if self.line_fault:
            return ZERO.copy()
        # Do not apply an old line while the planner still contains turn or
        # reversal components. Start the inner loop with a complete wheel sweep.
        primary = [w for w,x in requested.items() if x]
        aligned = (len({abs(planned[w]) for w in primary})==1 and
                   all(planned[w]*x>0 if x else not planned[w] for w,x in requested.items()))
        peak = min(abs(planned[w]) for w in primary)
        batch = WheelSync.coherent(motors,now)
        if not sync.tracking:
            if sync.fault:
                return ZERO.copy()
            if sync.samples or now-self.started>1.5:
                return self._fault('编码器不同步')
            # Already-armed key changes may occur before a new bias estimation
            # block. Require observed agreement after the old ramp has ended.
            moving = (aligned and now-self.started>=.36 and peak>=5 and self.along>=1.
                      and all(motors[drive.WHEEL_ID[w]].rpm*requested[w]*
                              (-1 if cfg.reverse[w] else 1)>0 for w in primary))
            if not batch or not (stopped or moving):
                return planned
            self.rolling = not stopped
        base=sync.apply(now,active,cfg,requested,planned,motors,stopped,path=self,rolling=self.rolling)
        if sync.fault or self.line_fault:
            return self._fault(self.line_fault or '编码器不同步')
        if not sync.tracking:
            return self._fault('编码器不同步')
        self.tracking=True
        # Keep the EN1 qualified 11 -> 12 straight release scan intact.
        straight = bool(self.unit[0] and not self.unit[1])
        if (not aligned or peak<max(6,limit*2//3) or not sync.samples or
                now-self.started<.26 or (straight and peak<limit)):
            self.phase='起步'
            return self._remember(now,base,base)
        if dt:
            self._advance(dt,peak,len(primary)==2)
        self.phase='闭环'
        return self._mix(base,requested,now)
