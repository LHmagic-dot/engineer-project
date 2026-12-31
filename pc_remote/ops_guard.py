"""Fail-closed, per-unlock OP2 or EN1 binding shared by the GUI and motor writer."""
import threading
import time

import heading_assist
from race_observation import WHEEL_TRIP_RPM
from mechanism_client import parse_status

# Match the existing parallel-client update deadline. The writer checks the
# original keyboard sample, not the latest telemetry or a serial keepalive.
INPUT_MAX_AGE = .120
INPUT_EXPIRED = "控制按键采样超时，松键后重新解锁"


def wheel_issue(motors, *, at_rest=False):
    if set(motors) != {1,2,3,4}:
        return '轮组不完整'
    samples=[(m,m.speed_at) for m in motors.values()]
    now = time.monotonic()
    for motor,stamp in samples:
        if stamp is None or not 0 <= now - stamp < .240:
            return '四轮转速反馈延迟'
        if at_rest and (motor.rpm != 0 or motor.target_rpm):
            return '等待四轮实际停稳'
    return None


def linked_status_ok(s):
    """One EN1 readiness rule for the GUI and the last check at the writer."""
    return bool(s and s["mix"] and s["ok"] and not s["fault"] and not s["armed"]
                and not s["yprobe"] and s["vec"] == 7 and s["xhost"] and s["uack"]
                and s["jh"] and (s["ready"] | s["vm"]) & 7 == 7
                and (not s["va"] or s["vd"]))


def chassis_only_status_ok(s,*,observed_done=False):
    """Race driving must not prepare, arm or send a vector to any mechanism."""
    if observed_done and not (s and s.get('js')==9 and s['ready']==7 and s['jh']==1
            and s.get('zw')==0 and s['axis']==255
            and not any(s[k] for k in ('token','seq','vs','vd'))):
        return False
    return bool(s and s['ok'] and s['mix'] and s['xhost'] and s['uack'] and s['jh']
                and s.get('vp') and s.get('sr') and s['vec']==7 and s['ready'] & 1
                and not (s['fault'] or s['busy'] or s['armed'] or s['va'] or s['vm']
                         or s['yprobe'] or (not observed_done and s.get('js',0))))


def manual(bridge):
    return bool(getattr(bridge,'encoder_v1',False))


def _manual_check(bridge, **kw):
    health=getattr(bridge,'can2_health',None)
    if health is not None:
        issue=health.issue()
        if issue:
            return issue,None
    if (not bridge.alive or getattr(bridge,'ops_v2',False)
            or getattr(bridge,'wheel_timeout',False) or getattr(bridge,'ops_trip',False)):
        return '四轮保护已触发，请停稳后断开重连', None
    issue, proof = bridge.encoder_link.check(**kw)
    if issue or not getattr(bridge, 'ops50', False):
        return issue, proof
    reading = heading_assist.feedback(bridge, time.monotonic())
    if not reading:
        return '等待有效的 OPS 50 Hz 补偿航向', None
    segment, row = reading
    if kw.get('start') and row[14] != 2:
        return '等待 OPS 四轮零速更新', None
    return None, (proof, bridge.ops_link, segment) if proof else None


def startup(bridge, *, allow_disabled=False):
    if manual(bridge):
        return _manual_check(bridge,start=True,allow_disabled=allow_disabled)
    if not getattr(bridge, 'ops_v2', False) or not bridge.alive:
        return '需要四轮版 OP2 固件', None
    if getattr(bridge, 'ops_trip', False):
        return '主控已锁定，请停稳后断开重连', None
    reading = heading_assist.feedback(bridge, time.monotonic())
    if not reading:
        return '等待有效的 OPS 补偿航向', None
    segment, row = reading
    if row[14] != 2:
        return '等待 OPS 四轮零速更新', None
    return None, (bridge.ops_link, segment)


class DriveBinding:
    """A good packet alone cannot release a trip. Only a new operator action can."""
    def __init__(self):
        self._lock = threading.Lock()
        self._session = None
        self._fault = None
        self._input_at = None
        self._wheel_watch = None

    def begin(self, bridge, *, linked=False, chassis_only=False):
        with self._lock:
            self._input_at = None
            self._wheel_watch = None
            self._linked = linked
            self._chassis_only = chassis_only
            self._axis_watch = getattr(bridge,'axis_watch',None)
            self._rejection = getattr(bridge, "mechanism_rejection", None)
            self._fault, self._session = startup(bridge)
            if chassis_only and (linked or self._axis_watch is None or not manual(bridge)
                                 or not getattr(bridge,'ops50',False)):
                self._fault,self._session = '需要赛速机构观察与 OPS50',None
            if not self._fault and self._axis_watch is not None:
                self._fault=self._axis_watch.check()
                if self._fault:self._session=None
            self._errors = getattr(bridge,"errors",0)
            return self._fault

    def watch_translation(self,motors,enable):
        # The reader publishes immutable tuples. Check intervening RPM at
        # both keyboard and final write guard, including during release.
        with self._lock:
            if not enable:
                self._wheel_watch=None
            elif self._wheel_watch is None and self._session is not None:
                self._wheel_watch=(motors,time.monotonic())

    def _wheel_excess(self):
        if self._wheel_watch is not None:
            motors,start=self._wheel_watch
            for mid,m in motors.items():
                if (abs(m.rpm or 0)>WHEEL_TRIP_RPM or
                        any(t>=start and type(r) is int and abs(r)>WHEEL_TRIP_RPM
                            for t,_,r in reversed(m.recent_speed))):
                    return f'ID{mid} 轮速超过 {WHEEL_TRIP_RPM} RPM'

    def end(self):
        with self._lock:
            self._wheel_watch = None
            self._input_at = None
            self._session = None

    def _expire_input(self, now):
        if self._input_at is not None and not 0 <= now-self._input_at < INPUT_MAX_AGE:
            self._fault = INPUT_EXPIRED
            self._session = self._input_at = None
        return self._fault == INPUT_EXPIRED

    def input_expired(self):
        with self._lock:
            return self._expire_input(time.monotonic())

    def sample_input(self, at, moving):
        """Only the keyboard owner can refresh or release the active wheel request."""
        with self._lock:
            now = time.monotonic()
            if self._expire_input(now) or self._session is None:
                return False
            if moving and (type(at) not in (int,float) or not 0 <= now-at < INPUT_MAX_AGE):
                self._fault = INPUT_EXPIRED
                self._session = self._input_at = None
                return False
            self._input_at = at if moving else None
            return not self._expire_input(now)

    def check(self, bridge, *, controller=None, sampled_at=None, axis_check=None):
        """No Tk, writes or motor locks. Also callable inside the serial lock."""
        with self._lock:
            if self._session is None:
                return self._fault or 'OPS 未解锁'
            failure = None
            if manual(bridge):
                if self._expire_input(time.monotonic()):
                    return INPUT_EXPIRED
                failure, current = _manual_check(bridge)
                failure = failure or self._wheel_excess()
                if not failure and getattr(bridge,'errors',0)!=self._errors:
                    failure = '串口拒绝指令或接收溢出，请停稳后重新解锁'
                if not failure and current != self._session:
                    failure = '四轮 EN1 数据不连续，请停稳后重新解锁'
                if not failure and self._axis_watch is not None:
                    if self._axis_watch is not getattr(bridge,'axis_watch',None):
                        failure = '机构观察会话已改变'
                    else:
                        failure = self._axis_watch.check()
                        if not failure and getattr(bridge,'mechanism_rejection',None) is not self._rejection:
                            failure = '主控拒绝机构指令'
                if not failure and self._chassis_only:
                    entry = getattr(bridge, "mechanism_status", None)
                    if not (entry and 0 <= time.monotonic()-entry[0] < .5
                            and chassis_only_status_ok(parse_status(entry[1]),
                                observed_done=getattr(self._axis_watch,'done_at',None) is not None)):
                        failure = '赛速机构状态异常或回读过期'
                if not failure and self._linked:
                    # A later good U? reply cannot erase a rejection between polls.
                    if getattr(bridge, "mechanism_rejection", None) is not self._rejection:
                        failure = "主控拒绝机构指令，请停稳后重新解锁"
                    elif controller is not None:
                        entry = getattr(bridge, "mechanism_status", None)
                        status = parse_status(entry[1]) if entry else None
                        if not (status and 0 <= time.monotonic() - entry[0] < .5
                                and linked_status_ok(status)):
                            failure = "三轴反馈过期或联动未就绪"
                        elif axis_check is not None and not axis_check(status):
                            failure = "机构会话、方向许可或就绪状态已变化"
                if not failure and controller is not None:
                    failure = controller.drive_issue() or wheel_issue(controller.motors)
                if not failure and sampled_at is not None and not 0 <= time.monotonic() - sampled_at < INPUT_MAX_AGE:
                    failure = INPUT_EXPIRED
            elif len(self._session) != 2:
                failure = '驾驶会话已改变，请停稳后重新连接'
            elif getattr(bridge, 'ops_trip', False):
                failure = '主控 OPS 保护触发，请停稳后断开重连'
            else:
                reading = heading_assist.feedback(bridge, time.monotonic())
                if reading is None:
                    failure = 'OPS 已过期或航向无效'
                elif (bridge.ops_link, reading[0]) != self._session:
                    failure = 'OPS 连接中断或数据不连续'
            if failure:
                self._session = None
                self._fault = failure
            return failure
