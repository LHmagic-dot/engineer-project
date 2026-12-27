"""Fail-closed, per-unlock OP2 or EN1 binding shared by the GUI and motor writer."""
import threading
import time

import heading_assist

# Match the existing parallel-client update deadline. The writer checks the
# original keyboard sample, not the latest telemetry or a serial keepalive.
INPUT_MAX_AGE = .120
INPUT_EXPIRED = "控制按键采样超时，松键后重新解锁"


def wheel_issue(motors, *, at_rest=False):
    if set(motors) != {1,2,3,4}:
        return '轮组不完整'
    now = time.monotonic()
    for motor in motors.values():
        if motor.speed_at is None or now - motor.speed_at >= .240:
            return '四轮转速反馈延迟'
        if at_rest and (motor.rpm != 0 or motor.target_rpm):
            return '等待四轮实际停稳'
    return None


def manual(bridge):
    return bool(getattr(bridge,'encoder_v1',False))


def _manual_check(bridge, **kw):
    if (not bridge.alive or getattr(bridge,'ops_v2',False)
            or getattr(bridge,'wheel_timeout',False) or getattr(bridge,'ops_trip',False)):
        return '四轮保护已触发，请停稳后断开重连', None
    return bridge.encoder_link.check(**kw)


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

    def begin(self, bridge):
        with self._lock:
            self._input_at = None
            self._fault, self._session = startup(bridge)
            self._errors = getattr(bridge,"errors",0)
            return self._fault

    def end(self):
        with self._lock:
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
            self._input_at = at if moving else None
            return not self._expire_input(now)

    def check(self, bridge):
        with self._lock:
            if self._session is None:
                return self._fault or 'OPS 未解锁'
            failure = None
            if manual(bridge):
                if self._expire_input(time.monotonic()):
                    return INPUT_EXPIRED
                failure, current = _manual_check(bridge)
                if not failure and getattr(bridge,'errors',0)!=self._errors:
                    failure = '串口拒绝指令或接收溢出，请停稳后重新解锁'
                if not failure and current != self._session:
                    failure = '四轮 EN1 数据不连续，请停稳后重新解锁'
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
