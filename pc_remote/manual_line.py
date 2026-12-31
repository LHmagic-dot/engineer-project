"""OPS50 feedback while a human holds a translation key. No destination or writer."""
import drive
import heading_assist as ha
from line_assist import ZERO
from line_monitor import course, project, world_vector
from ops_still import GroundWindow
from race_line import RaceLine, request_rpm, WHEEL_TRIP_RPM
from wheel_sync import WheelSync, COUNTS_PER_RPM_S


def supported(cfg,active,requested):
    if not (course(active) and ha.calibrated(cfg)
            and not cfg.strafe_a_pct and not cfg.strafe_d_pct):
        return False
    peak=max(map(abs,requested.values()))
    return (20<=peak<=request_rpm(active)
            and drive.wheel_speeds(*drive.axes_from_actions(active),peak,cfg)==requested
            and len({abs(v) for v in requested.values() if v})==1)


class ManualLine(RaceLine):
    def reset(self):
        super().reset()
        self.manual_active=False
        self.waiting=False
        self.settle=GroundWindow(120)
        self.since=None
        self.aligned=None
        self.wait_segment=None

    def telemetry(self):
        data=super().telemetry()
        if self.manual_active:
            data.update(manual=True,race=False,waiting=self.waiting)
            # There is no projected destination for a manual key.
            data.pop('predicted_mm',None)
        return data

    def _axial(self):
        if self.manual_active:
            return bool(self.unit and self.unit[0] and not self.unit[1])
        return super()._axial()

    def _aligned_coast(self,row,unit,batch,motors,targets):
        """Only rejoin an existing straight coast in the requested direction.

        Independent signed wheel speeds, a fresh position sweep and ground
        displacement must agree. Never drive to manufacture this evidence.
        """
        for mid,v in targets.items():
            m=motors[mid]
            if (m.speed_at<=self.since or
                    (v and (abs(m.rpm)<5 or m.rpm*v<=0 or abs(m.rpm)>abs(v)
                            or m.target_rpm*v<0)) or
                    (not v and (m.rpm or m.target_rpm))):
                self.aligned=None
                return False
        stamps=tuple(motors[i].speed_at for i in range(1,5))
        if self.aligned is None:
            self.aligned=(row,stamps,batch)
            return False
        a,prior,previous=self.aligned
        if (not all(b>p for b,p in zip(stamps,prior))
                or min(t for t,_ in batch.values())<=self.since):
            return False
        span=(row[1]-a[1])&0xffffffff
        if span>310:
            self.aligned=None
            return False
        # A fresh sweep alone may represent the *old* direction. Compare
        # two entire bursts, using electrical signs before chassis reversal.
        if any(t<=previous[w][0] for w,(t,x) in batch.items()):
            return False
        for w,(t,x) in batch.items():
            old,pos=previous[w]
            v=targets[drive.WHEEL_ID[w]]
            if (t-old>.36 or abs(x-pos)>WHEEL_TRIP_RPM*COUNTS_PER_RPM_S*(t-old)+96
                    or (v and (abs(x-pos)<=48 or (x-pos)*v<=0))
                    or (not v and abs(x-pos)>48)):
                self.aligned=None
                return False
        along,cross=project(a[3:5],world_vector(unit,a[5]),row)
        return (60<=span and 1.<=along<=.39*span+1.5
                and abs(cross)<min(2.,.16*along+.5)
                and abs(ha.angle(row[6]-a[6]))<=350)

    def manual(self,now,active,cfg,requested,planned,bridge,motors,sync,stopped):
        if self.line_fault:
            return ZERO.copy()
        self.engaged=self.manual_active=True
        if (not getattr(bridge,'ops50',False) or not getattr(bridge,'encoder_v1',False)
                or not supported(cfg,active,requested)):
            return self._fault('遥控轮组配置不符')
        if (set(motors)!={1,2,3,4} or any(m.speed_at is None or m.rpm is None
                or not 0<=now-m.speed_at<.24 for m in motors.values())):
            return self._fault('轮速反馈延迟')
        if any(abs(m.rpm)>WHEEL_TRIP_RPM for m in motors.values()):
            return self._fault('轮速异常')
        batch=WheelSync.coherent(motors,now)
        if not batch or sync.fault or (self.tracking and not sync.tracking):
            return self._fault('编码器不同步')
        key=(frozenset(active),tuple(requested.items()))
        if self.since is None:
            self.since=self.last_call=now
            self.lease_keys=key
        if self.lease_keys!=key:
            return self._fault('遥控方向已变化')
        elapsed=now-self.last_call
        if not 0<=elapsed<.100:
            return self._fault('遥控周期异常')
        self.last_call=now
        unit=course(active)
        reading=ha.pose_sample(bridge,now)
        if not reading:
            return self._fault('航向不可用')
        if not self.tracking:
            segment,row,_=reading
            if self.wait_segment is not None and segment!=self.wait_segment:
                return self._fault('数据中断')
            self.wait_segment=segment
            self.settle.add(row)
            if len(self.settle.poses)==1 and self.aligned and row[1]!=self.aligned[0][1]:
                self.aligned=None
            still=stopped and not any(m.rpm or m.target_rpm for m in motors.values())
            if self.waiting:
                still=still and self.settle.still() and all(m.speed_at>self.since for m in motors.values())
            if not still:
                self.waiting=True
                self.phase='换向制动'
                if now-self.since>1.7:
                    return self._fault('换向未确认停稳')
                if not self._aligned_coast(row,unit,batch,motors,drive.motor_targets(requested,cfg)):
                    return ZERO.copy()
                self.rolling=True
            self.waiting=False
            self.race_active=True
            self.limit=0.
            elapsed=0.
        prior_s,prior_n=self.along,self.cross_mm
        dt=self._read(now,unit,bridge,max_mm_ms=.43,reading=reading)
        if self.line_fault:
            return ZERO.copy()
        if dt:
            self.v_inst=(self.along-prior_s)*1000./dt
            self.velocity+=dt/(85.+dt)*(self.v_inst-self.velocity)
            if self._spinning(motors,requested,cfg):
                return self._fault('轮转与地面推进不符')
            self.side_rate=(40.*self.side_rate+1000.*(self.cross_mm-prior_n))/(40.+dt)
            if abs(self.along-prior_s)>.39*dt+1.5:
                return self._fault('地面速度过大')
        if self.along < -3 or abs(self.cross_mm)>26 or abs(self.error)>=2.45:
            return self._fault('偏离遥控方向')
        # The manual segment has no automatic travel/stop target. Match the
        # measured acceleration envelope. Never forward a previous direction
        # or an old auxiliary-pair correction into a fresh maneuver.
        top=max(map(abs,requested.values()))
        self.limit=min(float(top),self.limit+54.*elapsed)
        self.phase='加速' if self.limit<top else '闭环'
        safe={w:v if v*requested[w]>0 else 0 for w,v in planned.items()}
        return self._apply_translation(now,active,cfg,requested,safe,motors,sync,
                                       stopped,dt,round(self.limit))
