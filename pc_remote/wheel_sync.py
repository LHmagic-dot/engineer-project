"""Trim only leading wheels during equal-magnitude, single-axis manual runs.

0x36 is a signed motor-shaft count. It does not measure slip, chassis yaw
or distance on the floor. The origin belongs to one verified direction.
"""
import math
import drive

COUNTS_PER_RPM_S = 65536 / 60
SINGLE = {'forward','back','left','right','ccw','cw'}


class WheelSync:
    def __init__(self):
        self.reset()

    def reset(self):
        self._start = None
        self._disabled = False
        self.fault = ''
        self.reduction = dict.fromkeys(drive.WHEELS,0)
        self.span = None
        self.samples = 0
        self._stalled = dict.fromkeys(drive.WHEELS,0)
        self.reason = '等候单向起步'

    def _skip(self, reason, planned):
        self._disabled = True
        self.reason = reason
        self.span = None
        self.reduction = dict.fromkeys(drive.WHEELS,0)
        return planned

    @staticmethod
    def _batch(motors, now):
        frames = {w:getattr(motors[drive.WHEEL_ID[w]],'position_sample',None)
                  for w in drive.WHEELS}
        if not all(frames.values()):
            return None
        stamps = [f[0] for f in frames.values()]
        if not (0 <= now-max(stamps) and now-min(stamps)<.36 and max(stamps)-min(stamps)<=.035):
            return None
        return frames

    @staticmethod
    def coherent(motors, now):
        """At a burst boundary use the most recent *complete* four-wheel sweep."""
        batch = WheelSync._batch(motors,now)
        if batch:
            return batch
        choices = {}
        for w,mid in drive.WHEEL_ID.items():
            choices[w] = [p for p in getattr(motors[mid],'position_pair',()) if p and 0<=now-p[0]<.36]
        if not all(choices.values()):
            return None
        end = min(max(t for t,x in rows) for rows in choices.values())+.035
        result = {w:max((p for p in rows if p[0]<=end), default=None) for w,rows in choices.items()}
        if all(result.values()):
            times = [p[0] for p in result.values()]
            if max(times)-min(times)<=.035:
                return result

    def apply(self, now, actions, cfg, requested, planned, motors, stopped, *, path=None, rolling=False):
        if self.fault:
            return dict.fromkeys(drive.WHEELS,0)
        if self._disabled:
            return planned
        wheels = tuple(w for w in drive.WHEELS if requested[w]) if path else drive.WHEELS
        if (not actions<=SINGLE or not wheels or (not path and len(actions)!=1)
                or len({abs(requested[w]) for w in wheels})!=1 or not requested[wheels[0]]):
            return self._skip('组合或差速指令',planned)
        batch = self.coherent(motors,now) if path else self._batch(motors,now)
        if self._start is None:
            moving_start = bool(path and rolling and path.rolling)
            if not (stopped or moving_start) or not batch:
                return self._skip('等待下一次静止起步',planned)
            self._start = now
            self._initial = requested.copy()
            self._action = frozenset(actions)
            self._previous = self._origin = batch
            motor = drive.motor_targets(requested,cfg)
            self._direction = {w:1 if motor[drive.WHEEL_ID[w]]>0 else -1 for w in drive.WHEELS}
            self.reason = '同步起步'
        if actions!=self._action or requested!=self._initial:
            return self._skip('切换方向或档位',planned)
        # A burst can arrive across many GUI ticks. Consume only a full new
        # set and never interpret part of a batch as differential travel.
        if batch and all(batch[w][0]>self._previous[w][0] for w in drive.WHEELS):
            progress,step = {},{}
            for w,(at,x) in batch.items():
                last,prev = self._previous[w]
                elapsed = at-last
                if elapsed>.45:
                    return self._skip('等候位置重新同步',planned)
                if abs(x-prev)>150*COUNTS_PER_RPM_S*elapsed+900:
                    self.fault = drive.WHEEL_NAME[w]+'编码器跳变'
                    return dict.fromkeys(drive.WHEELS,0)
                if w not in wheels:
                    continue
                progress[w]=(x-self._origin[w][1])*self._direction[w]
                step[w]=(x-prev)*self._direction[w]
            self._previous = batch
            self.samples += 1
            tail = min(progress.values())
            self.span = max(progress.values())-tail
            top = max(abs(m.rpm) for m in motors.values())
            skew = max(t for t,x in batch.values())-min(t for t,x in batch.values())
            # UART serialization is not wheel motion. Suppress small phase
            # differences within the sampling uncertainty, especially at speed.
            noise = 72 + math.ceil(top*COUNTS_PER_RPM_S*max(.005,skew))
            floor = min(abs(planned[w]) for w in wheels)
            # A single frozen encoder cannot be used as a speed reference.
            # Require three independent batches with all peers actually moving.
            for w in wheels:
                isolated=(floor>=6 and abs(step[w])<48 and
                          min(dx for other,dx in step.items() if other!=w)>520)
                self._stalled[w]=self._stalled[w]+1 if isolated else 0
                if self._stalled[w]>=3:
                    self.fault=drive.WHEEL_NAME[w]+'行程未跟随'
                    return dict.fromkeys(drive.WHEELS,0)
            if tail < -max(480,noise*2):
                bad = min(progress,key=progress.get)
                self.fault = drive.WHEEL_NAME[bad]+'编码器方向不符'
                return dict.fromkeys(drive.WHEELS,0)
            if path:
                # Only change the sync reference. The integrity checks above
                # always use the raw encoder counts, including on a diagonal.
                path.observe(batch,progress,step)
                progress = {w:x+path.deficit(w,batch[w][0]) for w,x in progress.items()}
                tail = min(progress.values())
                self.span = round(max(progress.values())-tail)
            if (now-self._start>=.24 and floor>=6 and tail>0
                    and len({abs(planned[w]) for w in wheels})==1):
                self.reason = ''
                cap = min(5,max(1,floor//8))
                for w in wheels:
                    excess = max(0,progress[w]-tail-noise)
                    # One RPM closes 437 counts in 400 ms. Hysteresis and
                    # one step per 0x36 burst avoid chasing count noise.
                    demand = min(cap,excess/(.40*COUNTS_PER_RPM_S))
                    old = self.reduction[w]
                    change = int(demand>old+.56)-int(demand<old-.56)
                    self.reduction[w] = max(0,min(cap,old+change))
        # Individually fresh positions can belong to disjoint sweeps. A trim
        # expires with its last complete set, even if one wheel keeps updating.
        if now-min(t for t,_ in self._previous.values()) >= .36:
            return self._skip('位置不同步，下一次静止起步再校正',planned)
        # The original planner owns direction, release and maximum speed.
        return {w: (1 if v>0 else -1)*max(0,abs(v)-min(self.reduction[w],max(0,abs(v)-1)))
                for w,v in planned.items()}

    @property
    def tracking(self):
        return self._start is not None and not self._disabled and not self.fault

    def status(self):
        if self.fault or self.reason:
            return self.fault or self.reason
        return f'轮差 {self.span} 计数  ·  最大减速 {max(self.reduction.values())} RPM'
