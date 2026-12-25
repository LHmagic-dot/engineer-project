"""键盘开车的测试，不需要单片机：python test_keyboard_drive.py

用假串口桥记录发出去的 CAN 帧，核对每个按键组合对应的四个电机指令。
"""
import contextlib
import math
import os
import sys
import tempfile
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import drive  # noqa: E402
import x42s  # noqa: E402


class ValidOps:
    """Fresh 10 Hz stationary telemetry for legacy, non-OPS GUI tests only."""
    def read(self):
        now = time.monotonic()
        n = int(now * 10)
        tick = n * 100 & 0xffffffff
        data = (tick, tick, n & 65535, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 2, 1, n, 0,0,0,0,0)
        return 0, (now-.005, data)


class FakeBridge:
    """记录 send() 的假串口桥，接口和 x42s.SlcanBridge 一致。"""

    def __init__(self):
        self.frames = []
        self.lock = threading.Lock()
        self.on_frame = None
        self.alive = True
        self.ops_v2 = self.ops_supported = True
        self.ops_link = ValidOps()

    def send(self, ext_id, data):
        with self.lock:
            self.frames.append((ext_id >> 8, bytes(data)))

    def keepalive(self):
        pass

    def close(self):
        self.alive = False

    def speed_frames(self):
        """[(电机ID, 有符号RPM)]，只取 F6 速度帧。正 = DIR 0。"""
        out = []
        with self.lock:
            for mid, d in self.frames:
                if d[0] == 0xF6:
                    rpm = (d[2] << 8) | d[3]
                    out.append((mid, -rpm if d[1] else rpm))
        return out

    def clear(self):
        with self.lock:
            self.frames.clear()


class FlakyBridge(FakeBridge):
    """Records every attempt and fails sends for selected motor IDs."""

    def __init__(self, failing=()):
        super().__init__()
        self.failing = set(failing)
        self.attempts = []
        self.lock_held = []
        self.ctrl = None

    def send(self, ext_id, data):
        mid = ext_id >> 8
        self.attempts.append((mid, bytes(data)))
        self.lock_held.append(bool(self.ctrl and self.ctrl._lock.locked()))
        if mid in self.failing:
            raise OSError(f"send failed ID{mid}")
        super().send(ext_id, data)


ZERO = {w: 0 for w in drive.WHEELS}


class FakeClock:
    """Deterministic monotonic clock for filter/freshness tests."""

    def __init__(self, now=1000.0):
        self.now = float(now)

    def __call__(self):
        return self.now

    def advance(self, dt):
        self.now += dt


@contextlib.contextmanager
def fake_monotonic(clock):
    """Patch time.monotonic (shared module object) for drive.py/x42s.py."""
    original = time.monotonic
    time.monotonic = clock
    try:
        yield clock
    finally:
        time.monotonic = original


@contextlib.contextmanager
def gui_app(clock):
    """Create an App on a hidden Tk root with an isolated temporary config."""
    import tkinter as tk
    import keyboard_drive as kd

    directory = tempfile.mkdtemp(dir=os.path.dirname(os.path.abspath(__file__)))
    original_config = kd.CONFIG_PATH
    kd.CONFIG_PATH = os.path.join(directory, "drive_config.json")
    root = tk.Tk()
    root.withdraw()
    try:
        with fake_monotonic(clock):
            app = kd.App(root)
            app.keys.focused = lambda: True
            app.keys.actions = lambda: set()
            try:
                yield app
            finally:
                try:
                    root.destroy()
                except tk.TclError:
                    pass
    finally:
        kd.CONFIG_PATH = original_config
        for name in os.listdir(directory):
            os.remove(os.path.join(directory, name))
        os.rmdir(directory)


def feed_speed(ctrl, mid, rpm=0):
    direction = 1 if rpm < 0 else 0
    value = abs(int(rpm))
    ctrl._on_frame(mid << 8, bytes([0x35, direction, value >> 8, value & 0xFF, x42s.CHECK]))


def feed_position(ctrl, mid, position=0):
    direction = 1 if position < 0 else 0
    value = abs(int(position))
    ctrl._on_frame(mid << 8, bytes([0x36, direction]) + value.to_bytes(4, "big") + bytes([x42s.CHECK]))


def feed_status(ctrl, mid, status_h=0x03, status_m=0x01):
    ctrl._on_frame(mid << 8, bytes([0x3C, status_h, status_m, x42s.CHECK]))


def feed_wheel(ctrl, mid, status_h=0x03, status_m=0x01, rpm=0, position=0):
    """Inject one validated speed/position/status response for a motor."""
    feed_speed(ctrl, mid, rpm)
    feed_position(ctrl, mid, position)
    feed_status(ctrl, mid, status_h, status_m)


def feed_healthy(ctrl, wheels=None, **kwargs):
    for mid in (ctrl.motors if wheels is None else wheels):
        feed_wheel(ctrl, mid, **kwargs)


def zoh_x1(target, dt, tau=0.12):
    """Exact first filtered state after one ZOH step from zero."""
    return target * (1.0 - math.exp(-dt / tau))


def zoh_x2(target, dt, tau=0.12):
    """Exact second filtered state after one ZOH step from zero."""
    h = dt / tau
    return target * (1.0 - math.exp(-h) * (1.0 + h))


def zoh_x3(target, dt, tau=0.12):
    """Exact third (output) filtered state after one ZOH step from zero.

    U * (1 - exp(-t/tau) * (1 + t/tau + (t/tau)**2 / 2)).
    """
    h = dt / tau
    return target * (1.0 - math.exp(-h) * (1.0 + h + h * h / 2.0))


def zoh_reference(x1, x2, x3, target, dt, tau=0.12):
    """The documented three-state exact ZOH update."""
    h = dt / tau
    e = math.exp(-h)
    a, b, c = x1 - target, x2 - target, x3 - target
    return (target + a * e,
            target + (b + a * h) * e,
            target + (c + b * h + a * h * h / 2.0) * e)


def speeds_for(actions, speed=40, **cfg_kw):
    cfg = drive.DriveConfig(**cfg_kw)
    vx, vy, wz = drive.axes_from_actions(set(actions))
    return drive.wheel_speeds(vx, vy, wz, speed, cfg)


# ------------------------------------------------------------- drive logic
def test_forward_back():
    assert speeds_for({"forward"}) == {"LF": 40, "RF": 40, "LR": 40, "RR": 40}
    assert speeds_for({"back"}) == {"LF": -40, "RF": -40, "LR": -40, "RR": -40}


def test_strafe_left_is_mecanum_x_pattern():
    # 左平移：左前、右后往后滚；右前、左后往前滚
    assert speeds_for({"left"}) == {"LF": -40, "RF": 40, "LR": 40, "RR": -40}
    assert speeds_for({"right"}) == {"LF": 40, "RF": -40, "LR": -40, "RR": 40}


def test_strafe_swap_mirrors_left_right():
    assert speeds_for({"left"}, strafe_swap=True) == speeds_for({"right"})


def test_lateral_component_limit_with_and_without_trim():
    options=dict(strafe_rpm=40,strafe_a_pct=-5,strafe_d_pct=10)
    assert speeds_for({'left'},120,**options)==dict(LF=-40,RF=36,LR=36,RR=-40)
    assert speeds_for({'right'},80,**options)==dict(LF=40,RF=-33,LR=-33,RR=40)
    assert speeds_for({'left'},120,strafe_swap=True,**options)==dict(LF=36,RF=-40,LR=-40,RR=36)
    assert speeds_for({'right'},10,strafe_rpm=40)==dict(LF=10,RF=-10,LR=-10,RR=10)
    assert speeds_for({'left'},120,max_rpm=18,strafe_rpm=40)==dict(LF=-18,RF=18,LR=18,RR=-18)
    assert speeds_for({'forward','left'},120,**options)==dict(LF=0,RF=80,LR=80,RR=0)
    for actions in ({'forward'},{'back'},{'cw'},{'ccw'},{'left','right'},{'left','right','forward'}):
        assert speeds_for(actions,120,**options)==speeds_for(actions,120)
    for key in ('left','right'):
        for extra in (set(),{'forward'},{'cw'},{'back','ccw'}):
            s=speeds_for({key}|extra,120,**options)
            assert abs(-s['LF']+s['RF']+s['LR']-s['RR'])<=4*40+2
            assert max(map(abs,s.values()))<=120


def test_gui_strafe_start_only_from_confirmed_rest():
    for action, cap, moving, expected in (
            ('right',80,False,[12,-4,-12,12]),
            ('left',40,False,[-12,12,12,-12]),
            ('right',80,True,[2,-2,-2,2]),
            ('right',20,False,[1,-1,-1,1])):
        clock=FakeClock(412)
        with gui_app(clock) as app:
            br,ctrl=make_ctrl()
            app.bridge,app.ctrl=br,ctrl
            app.var_strafe.set(cap)
            app.set_gear(2)
            feed_healthy(ctrl)
            clock.advance(.10)
            feed_healthy(ctrl)
            if moving:
                feed_speed(ctrl,2,3)
                app.toggle_arm()
                assert not app.armed and not br.speed_frames()
                feed_healthy(ctrl)
            app.toggle_arm()
            assert app.armed
            # Retain the old launch assertion for motion *after* a valid unlock.
            if moving:feed_speed(ctrl,2,3)
            app.active={action}
            app._drive()
            assert app.speeds==ZERO
            clock.advance(.08)
            app._drive()
            assert [app.speeds[w] for w in drive.WHEELS]==expected
            clock.advance(.04)
            app.active=set()
            app._drive()
            assert not any(app.sent.values()) and app.speeds==ZERO
            # No launch on an immediate reversal before fresh zero feedback.
            app.active={'left'}
            app._drive()
            clock.advance(.08)
            app._drive()
            assert max(map(abs,app.speeds.values()))<5


def test_gui_strafe_handoff_and_cancellation():
    clock=FakeClock(415)
    with gui_app(clock) as app:
        br,ctrl=make_ctrl()
        app.bridge,app.ctrl=br,ctrl
        app.set_gear(2)
        app.var_strafe.set(80)
        feed_healthy(ctrl)
        clock.advance(.1)
        feed_healthy(ctrl)
        app.toggle_arm()
        app.active={'right'}
        seq=[]
        for i in range(9):
            if i in (3,6): feed_healthy(ctrl)  # wheel feedback now required within 240 ms
            app._drive()
            seq.append(app.speeds.copy())
            clock.advance(.04)
        assert [x['LF'] for x in seq]==[0,0,12,12,12,12,14,16,18]
        assert [x['RF'] for x in seq]==[0,0,-4,-12,-12,-12,-14,-16,-18]
        app.active={'left'}
        app._drive()
        assert app.speeds==seq[-1]
        clock.advance(.04)
        app._drive()
        assert 0<app.speeds['LF']<=seq[-1]['LF']
        app.emergency_stop()
        assert not app.armed and app.speeds==ZERO


def test_gui_strafe_reaches_full_speed_then_releases():
    clock=FakeClock(408)
    with gui_app(clock) as app:
        br,ctrl=make_ctrl()
        app.bridge,app.ctrl=br,ctrl
        app.set_gear(2)
        app.var_strafe.set(80)
        feed_healthy(ctrl)
        clock.advance(.10)
        feed_healthy(ctrl)
        app.toggle_arm()
        app.active={'left'}
        history=[]
        for i in range(46):
            if i:feed_healthy(ctrl)
            app._drive()
            history.append(app.speeds['RF'])
            clock.advance(.04)
        assert history[-1]==80 and max(history)==80
        assert all(0<=b-a<=3 for a,b in zip(history[2:],history[3:]))
        app.active.clear()
        app._drive()
        assert app.speeds==ZERO and not any(app.sent.values())


def test_gui_lateral_settings_and_release():
    clock=FakeClock(402)
    with gui_app(clock) as app:
        br,ctrl=make_ctrl()
        app.bridge,app.ctrl=br,ctrl
        feed_healthy(ctrl)
        app.var_strafe.set(0)
        app.toggle_arm()
        assert not app.armed
        app.var_strafe.set(20)
        app.var_trim_a.set(-5)
        app.var_trim_d.set(10)
        app.toggle_arm()
        assert app.armed
        app.active={'left'}
        for _ in range(45):
            clock.advance(.04)
            feed_healthy(ctrl)
            app._drive()
        assert app.sent=={1:18,2:-20,3:-18,4:20}
        app.active=set()
        clock.advance(.04)
        app._drive()
        assert not any(app.sent.values()) and app.speeds==ZERO
        app.active={'right'}
        clock.advance(.04)
        app._drive()
        assert app.speeds==ZERO and app.requested_speeds==dict(LF=20,RF=-16,LR=-16,RR=20)
        app.active=set()
        app.toggle_arm()
        assert not app.armed


def test_rotate_in_place():
    assert speeds_for({"ccw"}) == {"LF": -24, "RF": 24, "LR": -24, "RR": 24}
    assert speeds_for({"cw"}) == {"LF": 24, "RF": -24, "LR": 24, "RR": -24}
    assert speeds_for({"ccw"}, 20, rot_ratio=0.2) == {"LF": -4, "RF": 4, "LR": -4, "RR": 4}
    assert speeds_for({"ccw"}, 20, rot_ratio=1.0) == {"LF": -20, "RF": 20, "LR": -20, "RR": 20}
    assert speeds_for({"ccw"}, 500, max_rpm=120) == {"LF": -72, "RF": 72, "LR": -72, "RR": 72}


def test_diagonal_uses_two_wheels():
    assert speeds_for({"forward", "left"}) == {"LF": 0, "RF": 40, "LR": 40, "RR": 0}


def test_opposite_keys_cancel_and_nothing_is_zero():
    zero = {"LF": 0, "RF": 0, "LR": 0, "RR": 0}
    assert speeds_for({"forward", "back"}) == zero
    assert speeds_for(set()) == zero


def test_no_wheel_exceeds_speed_or_max():
    for combo in ({"forward", "left", "ccw"}, {"back", "right", "cw"}, {"forward", "cw"}):
        s = speeds_for(combo, speed=80)
        assert max(abs(v) for v in s.values()) == 80, (combo, s)
    s = speeds_for({"forward"}, speed=500, max_rpm=120)
    assert max(abs(v) for v in s.values()) == 120


def test_arc_turn_keeps_direction():
    s = speeds_for({"forward", "ccw"})              # 边走边左转：右侧比左侧快
    assert s["RF"] > s["LF"] > 0 and s["RR"] > s["LR"] > 0


def test_motor_targets_apply_reverse_and_ids():
    cfg = drive.DriveConfig()                       # 默认右侧两个反向
    t = drive.motor_targets({"LF": 40, "RF": 40, "LR": 40, "RR": 40}, cfg)
    assert t == {2: 40, 3: -40, 1: 40, 4: -40}


def test_arrow_keys_map_like_driving():
    assert drive.KEY_ACTIONS["up"] == "forward" and drive.KEY_ACTIONS["left"] == "ccw"


def test_config_roundtrip_and_bad_file():
    d = tempfile.mkdtemp(dir=os.path.dirname(os.path.abspath(__file__)))
    try:
        path = os.path.join(d, "cfg.json")
        cfg = drive.DriveConfig(gears=[10, 30, 70], strafe_swap=True)
        cfg.strafe_rpm,cfg.strafe_a_pct,cfg.strafe_d_pct=35,-5,8
        cfg.reverse["LF"] = True
        cfg.save(path)
        back = drive.DriveConfig.load(path)
        assert (back.strafe_rpm,back.strafe_a_pct,back.strafe_d_pct)==(35,-5,8)
        assert back.gears == [10, 30, 70] and back.strafe_swap and back.reverse["LF"]
        with open(path, "w", encoding="utf-8") as f:
            f.write('{"max_rpm": "abc"}')
        assert drive.DriveConfig.load(path).max_rpm == drive.DriveConfig().max_rpm
        with open(path, "w", encoding="utf-8") as f:
            f.write("not json")
        assert drive.DriveConfig.load(path).gears == drive.DriveConfig().gears
    finally:
        for name in os.listdir(d):
            os.remove(os.path.join(d, name))
        os.rmdir(d)


# -------------------------------------------------------- WheelTrajectory
def test_trajectory_first_step_returns_x3_not_x1():
    p = drive.WheelTrajectory()
    t = 10.0
    targets = {w: 40 for w in drive.WHEELS}
    assert p.update(targets, t) == ZERO          # first call only establishes time
    assert p._target == {w: 40.0 for w in drive.WHEELS}
    out = p.update(targets, t + 0.04)
    x1 = zoh_x1(40, 0.04)
    x2 = zoh_x2(40, 0.04)
    x3 = zoh_x3(40, 0.04)
    assert 11 < x1 < 12                          # x1 would round to 11 RPM
    assert 0.15 < x3 < 0.25                      # x3 is only ~0.19 RPM
    assert x1 - x3 > 10                          # output is not the first state
    assert out == ZERO                           # first 40 ms step rounds to zero
    for w in drive.WHEELS:
        assert abs(p._x1[w] - x1) < 1e-9
        assert abs(p._x2[w] - x2) < 1e-9
        assert abs(p._x3[w] - x3) < 1e-9


def test_trajectory_larger_step_returns_rounded_third_state():
    p = drive.WheelTrajectory()
    t = 0.0
    targets = {w: 120 for w in drive.WHEELS}
    p.update(targets, t)
    out = p.update(targets, t + 0.12)
    assert out == {w: int(round(zoh_x3(120, 0.12))) for w in drive.WHEELS}
    assert out[drive.WHEELS[0]] == 10             # x1 would be ~76 RPM here
    for w in drive.WHEELS:
        assert abs(p._x1[w] - zoh_x1(120, 0.12)) < 1e-9
        assert abs(p._x3[w] - zoh_x3(120, 0.12)) < 1e-9


def test_trajectory_retarget_advances_previous_target_without_step():
    p = drive.WheelTrajectory()
    t = 20.0
    targets = {w: 40 for w in drive.WHEELS}
    p.update(targets, t)
    t += 0.1
    x1, x2, x3 = zoh_reference(0.0, 0.0, 0.0, 40, 0.1)
    out = p.update(targets, t)
    assert out == {w: int(round(x3)) for w in drive.WHEELS}
    for w in drive.WHEELS:
        assert abs(p._x1[w] - x1) < 1e-9
        assert abs(p._x2[w] - x2) < 1e-9
        assert abs(p._x3[w] - x3) < 1e-9
    # Advance the OLD target over the tick, then accept the new one.
    t += 0.05
    x1, x2, x3 = zoh_reference(x1, x2, x3, 40, 0.05)
    out = p.update({w: -20 for w in drive.WHEELS}, t)
    for w in drive.WHEELS:
        assert abs(p._x1[w] - x1) < 1e-9
        assert abs(p._x2[w] - x2) < 1e-9
        assert abs(p._x3[w] - x3) < 1e-9
    assert out == {w: int(round(x3)) for w in drive.WHEELS}
    assert all(0 < v < 20 for v in out.values())  # x3 continues smoothly, no jump to -20
    assert p._target == {w: -20.0 for w in drive.WHEELS}
    # A same-time retarget changes no state and therefore no output.
    before = p.update({w: -20 for w in drive.WHEELS}, t)
    after = p.update({w: 5 for w in drive.WHEELS}, t)
    assert after == before


def test_trajectory_preserves_ratios_and_positive_bounds():
    p = drive.WheelTrajectory()
    t = 0.0
    targets = {"LF": 40, "RF": 20, "LR": 10, "RR": 5}
    p.update(targets, t)
    t += 0.2
    out = p.update(targets, t)
    assert out == {w: int(round(zoh_x3(v, 0.2))) for w, v in targets.items()}
    assert all(0 <= out[w] <= 40 for w in drive.WHEELS)
    for a, b in (("LF", "RF"), ("LF", "LR"), ("LF", "RR"), ("RF", "LR")):
        lhs, rhs = out[a] * targets[b], out[b] * targets[a]
        tolerance = 0.5 * (abs(targets[a]) + abs(targets[b]))
        assert abs(lhs - rhs) <= tolerance, (a, b, out)
    # No overshoot: a nonnegative target sequence keeps x3 inside [0, max seen].
    max_seen = 40
    for target in (40, 10, 60, 5, 20):
        t += 0.04
        out = p.update({w: target for w in drive.WHEELS}, t)
        assert all(0 <= out[w] <= max(max_seen, target) for w in drive.WHEELS)
        max_seen = max(max_seen, target)

    # After settling at 40, dropping to 10 decays monotonically from above.
    settled = drive.WheelTrajectory()
    t2 = 0.0
    target40 = {w: 40 for w in drive.WHEELS}
    settled.update(target40, t2)
    for _ in range(60):                            # 2.4 s: x3 has reached 40 RPM
        t2 += 0.04
        out = settled.update(target40, t2)
    assert out == target40
    last = None
    for _ in range(20):
        t2 += 0.04
        out = settled.update({w: 10 for w in drive.WHEELS}, t2)
        assert all(10 <= v <= 40 for v in out.values())
        if last is not None:
            assert all(out[w] <= last[w] for w in drive.WHEELS)
        last = out


def test_trajectory_rejects_bad_time_and_input_and_resets():
    p = drive.WheelTrajectory()
    t = 5.0
    assert p.update(ZERO, t) == ZERO
    for bad in (float("nan"), float("inf"), float("-inf")):
        try:
            p.update({w: bad for w in drive.WHEELS}, t + 0.04)
        except ValueError:
            pass
        else:
            raise AssertionError("nonfinite target accepted")
    try:
        p.update(ZERO, float("nan"))
    except ValueError:
        pass
    else:
        raise AssertionError("nonfinite clock accepted")
    try:
        p.update({"LF": 1}, t + 0.04)             # missing wheels
    except ValueError:
        pass
    else:
        raise AssertionError("incomplete target accepted")
    try:
        p.update(ZERO, t - 0.01)                 # backward time
    except ValueError:
        pass
    else:
        raise AssertionError("backward time accepted")
    p.update(ZERO, t + 0.04)
    try:
        p.update(ZERO, t + 0.04 + 0.251)         # stalled tick > 0.25 s
    except ValueError:
        pass
    else:
        raise AssertionError("clock gap accepted")
    # The failed update did not advance the timebase; 0.25 s is still allowed.
    assert p.update(ZERO, t + 0.04 + 0.25) == ZERO
    p.update({w: 40 for w in drive.WHEELS}, t + 0.29)
    p.reset(9.0)
    assert p._target == {w: 0.0 for w in drive.WHEELS}
    assert p._x1 == {w: 0.0 for w in drive.WHEELS}
    assert p._x2 == {w: 0.0 for w in drive.WHEELS}
    assert p._x3 == {w: 0.0 for w in drive.WHEELS}
    assert p.update({w: 40 for w in drive.WHEELS}, 9.0) == ZERO


# --------------------------------------------------------- MotorController
def make_ctrl(loop=False):
    br = FakeBridge()
    ctrl = x42s.MotorController(br, [3, 2, 4, 1], acc=10, heartbeat_ms=500, log=lambda m: None)
    if not loop:
        ctrl._running = False                       # 停掉周期线程，帧顺序可预测
        ctrl._thread.join(timeout=1)
    br.clear()
    return br, ctrl


def test_wheel_feedback_rejects_invalid_frames():
    _, ctrl = make_ctrl()
    motor = ctrl.motors[3]
    assert not motor.online
    tx_id = 3 << 8
    for frame in (
        bytes([0x35, 2, 0, 10, x42s.CHECK]),
        bytes([0x35, 0, 0, 10, 0]),
        bytes([0x36, 0, 0, 0, 0, 9, 0]),
        bytes([0x3C, 3, 1, 0]),
        bytes([0x35, 0, x42s.CHECK]),
        bytes([0xF6, 2, x42s.CHECK]),
    ):
        ctrl._on_frame(tx_id, frame)
        assert motor.last_seen == 0.0 and not motor.online, frame
        assert (motor.rpm, motor.position, motor.status_h, motor.status_m) == (None,) * 4
        assert (motor.speed_at, motor.position_at, motor.status_at) == (None,) * 3
    assert motor.last_ack == (0xF6, 2)


def test_wheel_feedback_keeps_last_valid_measurements():
    _, ctrl = make_ctrl()
    motor = ctrl.motors[3]
    tx_id = 3 << 8
    ctrl._on_frame(tx_id, bytes([0x35, 1, 0, 18, x42s.CHECK]))
    ctrl._on_frame(tx_id, bytes([0x36, 1, 0, 1, 0, 0, x42s.CHECK]))
    ctrl._on_frame(tx_id, bytes([0x3C, 3, 0x81, x42s.CHECK]))
    assert (motor.rpm, motor.position, motor.status_h, motor.status_m) == (-18, -65536, 3, 0x81)
    assert motor.online
    assert motor.speed_at is not None and motor.position_at is not None and motor.status_at is not None
    last_seen = motor.last_seen
    position_at = motor.position_at
    ctrl._on_frame(tx_id, bytes([0x36, 2, 0, 0, 0, 0, x42s.CHECK]))
    assert motor.position == -65536 and motor.last_seen == last_seen
    assert motor.position_at == position_at        # invalid frame cannot freshen the field


def test_set_targets_sends_immediately_only_changes():
    br, ctrl = make_ctrl()
    ctrl.set_targets({3: 40, 2: -40})
    assert br.speed_frames() == [(3, 40), (2, -40)]
    br.clear()
    ctrl.set_targets({3: 40, 2: -40})               # 没变化 -> 不重复发
    assert br.speed_frames() == []
    ctrl.set_targets({3: 0})
    assert br.speed_frames() == [(3, 0)] and ctrl.motors[3].zero_resends == 3


def test_finish_coast_once_after_two_fresh_zeros_and_cancel_on_restart():
    from unittest.mock import patch
    br, ctrl = make_ctrl()
    m = ctrl.motors[2]
    def sample(t, rpm=0):
        with patch('x42s.time.monotonic',return_value=t):
            ctrl._on_frame(2 << 8, bytes([0x35,0,0,rpm,x42s.CHECK]))
    sample(1.0)
    sample(1.1)
    assert not m.finish_coast(1.15)
    ctrl.set_targets({2: 80})
    ctrl.set_targets({2: 0})
    for t in (1.2,1.3,1.4):
        assert ctrl._speed_plan(t)==[(2,x42s.frame_speed(0,10))]
    sample(1.5)
    assert not ctrl._speed_plan(1.51) and not ctrl._speed_plan(1.59)
    sample(1.60,2)
    sample(1.70)
    assert not ctrl._speed_plan(1.71)
    sample(1.80)
    assert ctrl._speed_plan(1.85)==[(2,x42s.FRAME_STOP)]
    assert not ctrl._speed_plan(1.90)
    for command in (ctrl.set_targets,lambda d:ctrl.set_target(2,d[2])):
        command({2: 40})
        command({2: 0})
        for t in (2.0,2.1,2.2):ctrl._speed_plan(t)
        sample(2.3)
        sample(2.4)
        assert not ctrl._speed_plan(2.65)
        command({2: 12})
        assert ctrl._speed_plan(2.7)==[(2,x42s.frame_speed(12,10))]
        assert m.finish_after is None
        ctrl.stop_all()
        assert not ctrl._speed_plan(2.8)


def test_deadman_stops_when_ui_stops_feeding():
    logs = []
    br = FakeBridge()
    ctrl = x42s.MotorController(br, [3, 2, 4, 1], heartbeat_ms=0, log=logs.append)
    try:
        ctrl.feed(timeout=0.3)
        ctrl.set_targets({3: 40})
        for _ in range(8):                           # 一直喂：0.4 秒后还在转
            time.sleep(0.05)
            ctrl.feed(timeout=0.3)
        assert ctrl.motors[3].target_rpm == 40
        time.sleep(0.6)                              # 不喂了：死人开关触发
        assert ctrl.motors[3].target_rpm == 0
        assert any("无响应" in m for m in logs), logs
    finally:
        ctrl._running = False
        ctrl._thread.join(timeout=1)


def test_no_feed_means_deadman_off():
    br = FakeBridge()
    ctrl = x42s.MotorController(br, [3], heartbeat_ms=0, log=lambda m: None)
    try:
        ctrl.set_target(3, 40)                       # motor_gui.py 的用法：从不 feed
        time.sleep(0.5)
        assert ctrl.motors[3].target_rpm == 40
    finally:
        ctrl._running = False
        ctrl._thread.join(timeout=1)


# ------------------------------------------------------ measurement freshness
def test_drive_issue_requires_every_field_fresh():
    clock = FakeClock(100.0)
    with fake_monotonic(clock):
        br, ctrl = make_ctrl()
        feed_healthy(ctrl)
        br.clear()
        assert ctrl.drive_issue() is None
        assert br.frames == []                     # observation only: no writes

        # Status only is stale while speed/position are new.
        clock.now += 1.6
        for mid in ctrl.motors:
            feed_speed(ctrl, mid)
            feed_position(ctrl, mid)
        issue = ctrl.drive_issue()
        assert issue is not None and "状态" in issue, issue

        # Restore status; speed only is stale while position/status are new.
        for mid in ctrl.motors:
            feed_status(ctrl, mid)
        assert ctrl.drive_issue() is None
        clock.now += 0.61
        for mid in ctrl.motors:
            feed_position(ctrl, mid)
            feed_status(ctrl, mid)
        issue = ctrl.drive_issue()
        assert issue is not None and "转速" in issue, issue
        speed_at = {mid: m.speed_at for mid, m in ctrl.motors.items()}
        for mid in ctrl.motors:                     # ACK cannot freshen any field
            ctrl._on_frame(mid << 8, bytes([0xF6, 0x02, x42s.CHECK]))
        assert {mid: m.speed_at for mid, m in ctrl.motors.items()} == speed_at
        issue = ctrl.drive_issue()
        assert issue is not None and "转速" in issue, issue
        for mid in ctrl.motors:
            feed_speed(ctrl, mid)
        assert ctrl.drive_issue() is None

        # Position only is stale while speed/status are new.
        clock.now += 0.61
        for mid in ctrl.motors:
            feed_speed(ctrl, mid)
            feed_status(ctrl, mid)
        issue = ctrl.drive_issue()
        assert issue is not None and "位置" in issue, issue
        for mid in ctrl.motors:
            feed_position(ctrl, mid)
        assert ctrl.drive_issue() is None


def test_drive_issue_status_health_enable_stall_and_power_marker():
    clock = FakeClock(200.0)
    with fake_monotonic(clock):
        _, ctrl = make_ctrl()
        feed_healthy(ctrl, status_h=0x83, status_m=0x01)   # power marker bit7 ignored
        assert ctrl.drive_issue() is None
        feed_healthy(ctrl, status_h=0x01, status_m=0x01)   # calibration not ready
        assert "未就绪" in ctrl.drive_issue()
        feed_healthy(ctrl, status_h=0x13, status_m=0x01)   # overheat protection
        assert "未就绪" in ctrl.drive_issue()
        feed_healthy(ctrl, status_h=0x03, status_m=0x00)   # not enabled
        assert "未使能" in ctrl.drive_issue()
        feed_healthy(ctrl, status_h=0x03, status_m=0x0D)   # enabled + stall bits
        assert "堵转" in ctrl.drive_issue()
        feed_healthy(ctrl, status_h=0x03, status_m=0x01)
        assert ctrl.drive_issue() is None
        # One wheel without fresh feedback blocks the whole drive.
        feed_healthy(ctrl, wheels=[mid for mid in ctrl.motors if mid != 4])
        clock.now += 0.7
        for mid in (3, 2, 1):
            feed_healthy(ctrl, wheels=[mid])
        issue = ctrl.drive_issue()
        assert issue is not None and "ID4" in issue, issue


# ---------------------------------------------------------- stop/close safety
def test_stop_all_attempts_every_wheel_under_lock_and_raises_first():
    br = FlakyBridge(failing={2, 4})
    ctrl = x42s.MotorController(br, [3, 2, 4, 1], heartbeat_ms=0, log=lambda m: None)
    ctrl._running = False
    ctrl._thread.join(timeout=1)
    br.ctrl = ctrl
    br.attempts.clear()
    br.lock_held.clear()
    try:
        ctrl.stop_all()
    except OSError as exc:
        assert "ID2" in str(exc)                   # first failure, not a later one
    else:
        raise AssertionError("stop_all must re-raise the first send error")
    assert [mid for mid, _ in br.attempts] == [3, 2, 4, 1]
    assert all(data == x42s.FRAME_STOP for _, data in br.attempts)
    assert all(br.lock_held)                       # all FE writes serialized under lock
    assert all(m.target_rpm == 0 for m in ctrl.motors.values())


def test_motor_controller_close_stops_thread_after_stop_error():
    br = FlakyBridge(failing={1, 2, 3, 4})
    ctrl = x42s.MotorController(br, [3, 2, 4, 1], heartbeat_ms=0, log=lambda m: None)
    br.ctrl = ctrl
    try:
        ctrl.close()
    except OSError:
        pass
    assert not ctrl._running
    assert not ctrl._thread.is_alive()


# --------------------------------------------------------------- GUI smoke
def test_gui_drives_motors():
    import tkinter as tk
    import keyboard_drive as kd

    d = tempfile.mkdtemp(dir=os.path.dirname(os.path.abspath(__file__)))
    kd.CONFIG_PATH = os.path.join(d, "drive_config.json")   # 不碰真实配置
    root = tk.Tk()
    clock = FakeClock(400.0)
    try:
        with fake_monotonic(clock):
            app = kd.App(root)
            held = set()
            app.keys.actions = lambda: set(held)
            app.keys.focused = lambda: True
            br, ctrl = make_ctrl()
            app.bridge, app.ctrl = br, ctrl
            feed_healthy(ctrl)                     # fresh valid Emm feedback
            assert isinstance(app.planner, drive.WheelTrajectory)

            app._drive()                           # 锁定状态：按键不起作用
            held.add("forward")
            app.active = app.keys.actions()
            app._drive()
            assert br.speed_frames() == [], br.speed_frames()

            app.toggle_arm()                       # 已按下方向键时禁止解锁
            assert not app.armed
            held.clear()
            app.toggle_arm()
            held.add("forward")
            assert app.armed
            br.clear()
            app.tick()                             # 首拍只建立时间基准，输出 0
            assert app.speeds == ZERO
            assert br.speed_frames() == []
            for _ in range(50):                    # 40 ms 节拍平滑到稳态
                feed_healthy(ctrl)                 # real firmware keeps reporting
                clock.advance(0.04)
                app.tick()
            assert app.requested_speeds == {w: 40 for w in drive.WHEELS}
            assert app.speeds == {w: 40 for w in drive.WHEELS}
            assert dict(br.speed_frames()) == {2: 40, 3: -40, 1: 40, 4: -40}

            br.clear()
            held.clear()                           # 松手 -> 请求清零，立即发 0
            clock.advance(0.04)
            app.tick()
            assert app.requested_speeds == ZERO and app.speeds == ZERO
            assert dict(br.speed_frames()) == {3: 0, 2: 0, 4: 0, 1: 0}

            app.var_strafe.set(80)                 # 显式允许原有满档横移
            held.add("left")
            app.set_gear(2)                        # 3 档 80 RPM
            br.clear()
            clock.advance(0.04)
            app.tick()                             # 刚复位：从零开始
            for _ in range(50):
                feed_healthy(ctrl)
                clock.advance(0.04)
                app.tick()
            assert app.speeds == {"LF": -80, "RF": 80, "LR": 80, "RR": -80}
            assert dict(br.speed_frames()) == {2: -80, 3: -80, 1: 80, 4: 80}

            br.clear()
            app.emergency_stop()                   # 空格：FE 立即停止 + 锁定
            assert not app.armed
            assert app.speeds == ZERO and app.requested_speeds == ZERO
            assert sorted(m for m, d in br.frames if d[:2] == b"\xfe\x98") == [1, 2, 3, 4]

            br.clear()
            held.clear()
            feed_healthy(ctrl)                    # 长时间形后刷新反馈
            app.test_one("LF")                     # 单轮测试保持直接输出
            assert app.test_wheel is not None
            clock.advance(0.04)
            app.tick()
            assert br.speed_frames() == [(2, app.cfg.gears[0])]
            app.test_wheel = ("LF", 0)             # 时间到 -> 停
            br.clear()
            app.tick()
            assert dict(br.speed_frames()) == {2: 0}

            app.var_rev["LF"].set(True)            # 勾“反向”立即生效
            assert app.cfg.reverse["LF"]
            app.save_config()
            assert os.path.exists(kd.CONFIG_PATH)
            app.on_close()
    finally:
        try:
            root.destroy()
        except tk.TclError:
            pass
        for name in os.listdir(d):
            os.remove(os.path.join(d, name))
        os.rmdir(d)


def test_embedded_imu_updates_while_driving():
    import tkinter as tk
    import keyboard_drive as kd
    from sensor_view import TelemetryStore
    from test_sensor_view import PACKET

    root=tk.Tk()
    root.withdraw()
    ctrl=None
    clock=FakeClock(700.0)
    try:
        with fake_monotonic(clock):
            app=kd.App(root)
            bridge,ctrl=make_ctrl()
            bridge.sensor_supported=True
            bridge.telemetry=TelemetryStore()
            bridge.telemetry.accept(PACKET+' fe=0')
            app.bridge,app.ctrl=bridge,ctrl
            feed_healthy(ctrl)
            app.keys.actions=lambda:set()
            app.keys.focused=lambda:True
            app.toggle_arm()
            app.keys.actions=lambda:{'forward'}
            assert app.armed
            bridge.clear()
            app.tick()                           # first planner tick establishes time
            for _ in range(3):
                clock.advance(0.04)
                app.tick()
            moving=dict(bridge.speed_frames())
            assert moving and all(abs(v)>0 for v in moving.values()), moving
            assert '-0.045' in app.imu_panel.labels['accel'].cget('text')
            assert '未启用' in app.imu_panel.labels['flow_mode'].cget('text')
            assert '不可判断' in app.imu_panel.labels['slip'].cget('text')
            assert app.imu_panel.frame.winfo_toplevel() is root
            before=list(bridge.frames)
            app.imu_panel.refresh(bridge)
            assert bridge.frames==before  # Readout never writes to the bridge.
            root.update_idletasks()
            assert root.winfo_reqwidth()<=1280
            assert root.winfo_reqheight()<=740
            bridge.telemetry.accept(PACKET.replace('iv=1','iv=0')+' fe=0')
            bridge.clear()
            requested=dict(app.requested_speeds)
            clock.advance(0.04)
            app.tick()
            assert app.imu_panel.labels['accel'].cget('text')=='--'
            assert app.armed
            assert app.requested_speeds==requested   # Sensor invalidity changes no target.
            assert not any(d[:2]==b'\xfe\x98' for _,d in bridge.frames)
            app.emergency_stop()
            assert not app.armed
            assert sorted(mid for mid,d in bridge.frames if d[:2]==b'\xfe\x98')==[1,2,3,4]
    finally:
        if ctrl is not None:
            ctrl._running=False
            thread=getattr(ctrl,'_thread',None)
            if thread is not None:thread.join(timeout=1)
        root.destroy()


# ------------------------------------------------- trajectory GUI integration
def test_gui_trajectory_preserves_ratios_and_zero_reset():
    clock = FakeClock(300.0)
    with gui_app(clock) as app:
        held = set()
        app.keys.actions = lambda: set(held)
        app.keys.focused = lambda: True
        br, ctrl = make_ctrl()
        app.bridge, app.ctrl = br, ctrl
        feed_healthy(ctrl)
        app.toggle_arm()
        assert app.armed
        held.update({"forward", "ccw"})            # requests LF/LR 10, RF/RR 40
        app.active = app.keys.actions()
        br.clear()
        app.tick()                                 # establish time, output zero
        assert app.speeds == ZERO
        clock.advance(0.2)
        app.tick()
        assert app.requested_speeds == {"LF": 10, "RF": 40, "LR": 10, "RR": 40}
        # x3 is a three-stage filter, so 0.2 s is still early in the rise.
        assert app.speeds == {"LF": 2, "RF": 9, "LR": 2, "RR": 9}, app.speeds
        for _ in range(4):                         # ~1 s total: both settle near target
            feed_healthy(ctrl)
            clock.advance(0.2)
            app.tick()
        assert app.speeds == {"LF": 10, "RF": 40, "LR": 10, "RR": 40}  # ratio intact

        feed_healthy(ctrl)  # keep the independent 240 ms wheel guard fresh
        held.clear()                               # zero requested: reset + immediate 0
        app.active = app.keys.actions()
        br.clear()
        clock.advance(0.04)
        app.tick()
        assert app.requested_speeds == ZERO and app.speeds == ZERO
        assert dict(br.speed_frames()) == {2: 0, 3: 0, 1: 0, 4: 0}
        assert not any(data[:2] == b"\xfe\x98" for _, data in br.frames)

        held.add("forward")                        # reset planner: no stale state resumes
        app.active = app.keys.actions()
        br.clear()
        clock.advance(0.04)
        app.tick()
        assert app.speeds == ZERO and br.speed_frames() == []
        clock.advance(0.04)
        app.tick()
        assert app.speeds["LF"] == 0               # x3 still below 1 RPM
        clock.advance(0.04)
        app.tick()
        assert app.speeds["LF"] > 0
        assert all(0 <= v <= 40 for v in app.speeds.values())


def test_gui_arming_requires_fresh_feedback_and_locks_on_loss():
    clock = FakeClock(500.0)
    with gui_app(clock) as app:
        br, ctrl = make_ctrl()
        app.bridge, app.ctrl = br, ctrl

        app.toggle_arm()                           # no feedback: enable sent, not armed
        assert not app.armed
        assert any(data == x42s.frame_enable(True) for _, data in br.frames)

        feed_healthy(ctrl, status_m=0x00)          # feedback but disabled
        br.clear()
        app.toggle_arm()
        assert not app.armed
        assert any(data == x42s.frame_enable(True) for _, data in br.frames)

        feed_healthy(ctrl, status_m=0x01)          # valid feedback after enabling
        app.toggle_arm()
        assert app.armed

        held = set()
        app.keys.actions = lambda: set(held)
        app.keys.focused = lambda: True
        held.add("forward")
        app.active = app.keys.actions()
        br.clear()
        app.tick()                                 # establish planner timebase
        for _ in range(3):                         # x3 needs >1 tick to clear 1 RPM
            clock.advance(0.04)
            app.tick()
        assert any(abs(v) > 0 for _, v in br.speed_frames()), br.speed_frames()

        clock.advance(0.7)                         # speed/position feedback lost
        br.clear()
        app.tick()
        assert not app.armed
        assert app.speeds == ZERO and app.requested_speeds == ZERO
        assert sorted(mid for mid, data in br.frames if data[:2] == b"\xfe\x98") == [1, 2, 3, 4]


def test_gui_test_mode_uses_direct_speed_and_stops_on_loss():
    clock = FakeClock(600.0)
    with gui_app(clock) as app:
        br, ctrl = make_ctrl()
        app.bridge, app.ctrl = br, ctrl
        feed_healthy(ctrl)
        br.clear()
        app.test_one("LF")
        assert app.test_wheel is not None
        clock.advance(0.04)
        app.tick()
        assert br.speed_frames() == [(2, app.cfg.gears[0])]   # direct, not shaped
        assert app.speeds == {"LF": app.cfg.gears[0], "RF": 0, "LR": 0, "RR": 0}

        clock.advance(0.7)                         # feedback lost during test
        br.clear()
        app.tick()
        assert app.test_wheel is None
        assert not app.armed
        assert app.speeds == ZERO and app.requested_speeds == ZERO
        assert sorted(mid for mid, data in br.frames if data[:2] == b"\xfe\x98") == [1, 2, 3, 4]


def test_timeout_report_requires_reconnect_and_short_writes_fail():
    br, ctrl = make_ctrl()
    feed_healthy(ctrl)
    bridge = x42s.SlcanBridge.__new__(x42s.SlcanBridge)
    bridge._handle_line("W,TIMEOUT")
    br.wheel_timeout = bridge.wheel_timeout
    assert "重新连接" in ctrl.drive_issue()
    bridge._wlock = threading.Lock()
    bridge.ser = type("Partial", (), {"write": lambda self, data: len(data)-1})()
    try:
        bridge._write("C\r")
    except OSError:
        pass
    else:
        raise AssertionError("short write accepted")


def test_gui_fault_recovery_is_explicit_and_separate_from_enter():
    from test_parallel_client import status
    clock=FakeClock(725)
    with gui_app(clock) as app:
        br,ctrl=make_ctrl()
        app.bridge,app.ctrl=br,ctrl
        feed_healthy(ctrl)
        logs,commands=[],[]
        br._write=commands.append
        app.log=logs.append
        for i in range(30):
            clock.advance(.01)
            feed_speed(ctrl,3,0)
        ctrl._on_frame(3<<8,bytes([0xfe,2,x42s.CHECK]))
        clock.advance(.02)
        feed_speed(ctrl,3,-1)
        br.mechanism_status=(clock(),status(fault=1,mix=1,uack=1))
        arm=app.mechanisms
        arm.tick()
        assert len(ctrl.motors[3].recent_speed)==24
        clock.advance(.01)
        feed_speed(ctrl,3,27)
        br.mechanism_fault=(clock(),'UF,source=APP,reason=CHASSIS_FEEDBACK,axis=255,at=424170,why=MOTION,wheel=3,rpm=1,age=0')
        arm.tick()
        trace=[msg for msg in logs if 'ID3 近期轮速' in msg]
        assert len(trace)==1 and 'FE' in trace[0] and '/-1' in trace[0] and '/27' not in trace[0]
        logs.clear()
        for _ in range(4):app.toggle_arm()
        assert not app.armed and len(logs)==1 and 'ID3' in logs[0] and '复位故障锁' in logs[0]
        assert '复位故障锁' in app._banner()[0] and not any('UR' in cmd for cmd in commands)
        app._redraw()
        app.btn_reset.invoke()
        assert commands.count('US\rUR\rU?\r')==1 and not app.armed
        clock.advance(.04)
        br.mechanism_status=(clock(),status(mix=1,uack=1))
        arm.tick()
        assert not app.armed and '停稳' in app._banner()[0]
        feed_healthy(ctrl)  # the old 27 RPM reading must not be accepted at unlock
        app._redraw()
        assert not app.armed and 'Enter' in app._banner()[0]
        from types import SimpleNamespace
        event=SimpleNamespace(widget=app.root)
        app._return_press(event)
        app._return_press(event)
        assert app.armed
        app._return_release(event)
        app._return_press(event)
        assert not app.armed


def test_gui_combined_control_both_orders_and_stop():
    from test_parallel_client import status
    for chassis_first,hold in ((True,0),(False,0),(True,1),(False,1)):
        clock=FakeClock(725)
        with gui_app(clock) as app:
            br,ctrl=make_ctrl()
            app.bridge,app.ctrl=br,ctrl
            feed_healthy(ctrl)
            arm=app.mechanisms
            commands=[]
            br._write=commands.append
            axis_keys=set()
            arm.key_down=lambda vk:vk in axis_keys
            arm.keyboard_eligible=lambda panel_only=False:not panel_only
            br.mechanism_status=(clock(),status(mix=1,uack=1,ymax=5000,jh=hold))
            arm.tick()
            if chassis_first:app.toggle_arm()
            axis_keys.update(map(ord,'JKL'))
            clock.advance(.02);arm.tick()
            assert commands[-1]==('UBH\r' if hold else 'UBD\r')
            clock.advance(.02)
            br.mechanism_status=(clock(),status(1,1,mix=1,uack=1,vd=1,ymax=5000,jh=hold))
            arm.tick()
            if not chassis_first:app.toggle_arm()
            assert app.armed and arm.parallel.linked
            app.keys.actions=lambda:{'forward'}
            for _ in range(5):
                br.mechanism_ack=(clock(),'UK,V,00000001,%04X'%arm.parallel.sequence)
                clock.advance(.04);arm.tick();app.tick()
            assert any(app.speeds.values()) and arm.parallel.values==[3500,150,150]
            if hold:
                axis_keys.remove(ord('J'))
                feed_healthy(ctrl)
                for mask,expected in [('06',[0,150,150]),('00',[0,0,0])]:
                    if mask=='00':axis_keys.clear()
                    clock.advance(.05)
                    br.mechanism_status=(clock(),status(1,1,arm.parallel.sequence,mix=1,uack=1,vd=1,ymax=5000,jh=2,busy=1,vm=mask))
                    arm.tick();app.tick()
                    assert any(app.speeds.values()) and arm.parallel.values==expected
                    assert arm.drive_compatible() and app.armed and arm.parallel.busy()
                    assert commands[-1].startswith('UV')
            assert not any(d==x42s.FRAME_STOP for _,d in br.frames)
            app.keys.actions=lambda:set()
            app.tick()
            assert app.armed and not any(app.speeds.values()) and arm.parallel.busy()
            app.emergency_stop()
            assert commands[-2:]==['UX\r','US\r'] and not arm.parallel.busy() and not app.armed
            assert sorted(i for i,d in br.frames if d==x42s.FRAME_STOP)==[1,2,3,4]


def test_chassis_focus_guard_and_explicit_rearm():
    from unittest.mock import patch
    clock = FakeClock(730.0)
    with gui_app(clock) as app:
        br, ctrl = make_ctrl()
        app.bridge, app.ctrl = br, ctrl
        held = set()
        app.keys.actions = lambda: set(held)
        feed_healthy(ctrl)
        app.toggle_arm()
        assert app.armed
        held.add("forward")
        app.tick()
        clock.advance(.2)
        app.tick()
        assert any(app.speeds.values())
        br.clear()
        app.keys.focused = lambda: False
        app.tick()
        assert not app.armed and not any(app.speeds.values())
        assert sorted(i for i,d in br.frames if d == x42s.FRAME_STOP)==[1,2,3,4]
        br.clear()
        app.keys.focused = lambda: True
        app.tick()
        app.toggle_arm()
        app.test_one("LF")
        assert not app.armed and not app.test_wheel and not br.speed_frames()
        held.clear()
        app.test_one("LF")
        app.tick()
        assert app.test_wheel and any(app.speeds.values())
        br.clear()
        app.keys.focused = lambda: False
        app.tick()
        assert not app.test_wheel and not any(app.speeds.values())
        assert len([d for _,d in br.frames if d == x42s.FRAME_STOP])==4
        app.keys.focused = lambda: True
        app.toggle_arm()
        assert app.armed
        with patch("keyboard_drive.typing_focus", return_value=True):
            app.tick()
            assert not app.armed
        app.toggle_arm()
        assert app.armed
        br.clear()
        app.toggle_arm()
        assert not app.armed and len([d for _,d in br.frames if d == x42s.FRAME_STOP])==4


def test_gui_stalled_tick_emergency_stops():
    clock = FakeClock(800.0)
    with gui_app(clock) as app:
        held = set()
        app.keys.actions = lambda: set(held)
        app.keys.focused = lambda: True
        br, ctrl = make_ctrl()
        app.bridge, app.ctrl = br, ctrl
        feed_healthy(ctrl)
        app.toggle_arm()
        assert app.armed
        held.add("forward")
        app.active = app.keys.actions()
        app.tick()
        for _ in range(3):                         # x3 needs >1 tick to clear 1 RPM
            clock.advance(0.04)
            app.tick()
        assert app.speeds["LF"] > 0

        br.clear()
        logs = []
        original_log = app.log
        app.log = lambda message: (logs.append(message), original_log(message))
        clock.advance(0.3)                         # stalled UI tick > 0.25 s
        feed_healthy(ctrl)  # the CAN reader is healthy while the GUI stalls
        app.tick()
        assert not app.armed
        assert app.speeds == ZERO and app.requested_speeds == ZERO
        assert br.speed_frames() == []
        assert sorted(mid for mid, data in br.frames if data[:2] == b"\xfe\x98") == [1, 2, 3, 4]
        assert any("时间" in message for message in logs)


def test_gui_calibration_change_stops_and_locks_before_remapping():
    clock = FakeClock(1000.0)
    with gui_app(clock) as app:
        held = set()
        app.keys.actions = lambda: set(held)
        app.keys.focused = lambda: True
        br, ctrl = make_ctrl()
        app.bridge, app.ctrl = br, ctrl
        feed_healthy(ctrl)
        app.toggle_arm()
        assert app.armed
        held.add("forward")
        app.active = app.keys.actions()
        app.tick()                                 # establish planner timebase
        for _ in range(4):
            feed_healthy(ctrl)
            clock.advance(0.04)
            app.tick()
        assert app.requested_speeds == {w: app.cfg.gears[app.gear] for w in drive.WHEELS}
        assert any(app.speeds.values()) and any(app.sent.values())

        br.clear()
        app.var_rev["LF"].set(True)                # calibration change while running
        assert not app.armed
        assert app.test_wheel is None
        assert app.speeds == ZERO and app.requested_speeds == ZERO
        assert all(v == 0 for v in app.sent.values())
        assert app.cfg.reverse["LF"] is True       # new mapping applied only after stop
        assert sorted(mid for mid, data in br.frames if data[:2] == b"\xfe\x98") == [1, 2, 3, 4]
        assert br.speed_frames() == []             # remap never emitted a speed frame

        feed_healthy(ctrl)
        held.clear()
        app.test_one("LF")                         # test mode is calibration-sensitive too
        assert app.test_wheel is not None
        clock.advance(0.04)
        app.tick()
        expected_motor = -app.cfg.gears[0] if app.cfg.reverse["LF"] else app.cfg.gears[0]
        assert br.speed_frames() == [(2, expected_motor)]
        assert app.speeds["LF"] == app.cfg.gears[0]

        br.clear()
        app.var_swap.set(not app.cfg.strafe_swap)  # second calibration change while testing
        assert not app.armed and app.test_wheel is None
        assert app.speeds == ZERO and app.requested_speeds == ZERO
        assert app.cfg.strafe_swap is True
        assert sorted(mid for mid, data in br.frames if data[:2] == b"\xfe\x98") == [1, 2, 3, 4]
        assert br.speed_frames() == []


def test_gui_emergency_stop_write_error_logs_and_disconnects():
    clock = FakeClock(900.0)
    with gui_app(clock) as app:
        br, ctrl = make_ctrl()
        app.bridge, app.ctrl = br, ctrl

        def fail_stop():
            raise OSError("FE write failed")

        ctrl.stop_all = fail_stop
        app.emergency_stop()                       # must not raise or recurse
        assert not app.armed
        assert app.ctrl is None and app.bridge is None
        assert not br.alive                        # bridge cleanup still ran
        assert any("写入失败" in message for message in app._log_queue)


# ----------------------------------------------------------- RelativeTurn
RT_GEOM = dict(wheel_radius_m=0.1, wheelbase_m=0.5, track_m=0.4, gear_ratio=1.0)


def turn_counts(degrees, start=None):
    """Encoder counts for a pure body turn from the given start pose."""
    start = ZERO if start is None else start
    half_span = (RT_GEOM["wheelbase_m"] + RT_GEOM["track_m"]) / 2.0
    wheel_angle = half_span * math.radians(degrees) / RT_GEOM["wheel_radius_m"]
    amount = wheel_angle * 65536.0 / (2.0 * math.pi) / RT_GEOM["gear_ratio"]
    return {"LF": start["LF"] - amount, "RF": start["RF"] + amount,
            "LR": start["LR"] - amount, "RR": start["RR"] + amount}


def assert_value_error(fn):
    try:
        fn()
    except ValueError:
        return
    raise AssertionError("expected ValueError")


def test_relative_turn_analytic_90_degree_endpoint():
    start = {"LF": 1000, "RF": -250, "LR": 300, "RR": 40}
    t = drive.RelativeTurn(start, 90.0, 10.0, **RT_GEOM)
    assert not t.done and t.angle_degrees == 0.0 and t.remaining_degrees == 90.0
    out = t.update(start, 10.1)
    assert out == {"LF": -12, "RF": 12, "LR": -12, "RR": 12}   # capped at 12 RPM
    assert not t.done
    out = t.update(turn_counts(90, start), 10.2)              # exactly at target
    assert out == ZERO and t.done
    assert abs(t.angle_degrees - 90.0) < 1e-9
    assert abs(t.remaining_degrees) < 1e-9
    assert turn_counts(90) == {"LF": -73728.0, "RF": 73728.0, "LR": -73728.0, "RR": 73728.0}


def test_relative_turn_half_turn_progress():
    t = drive.RelativeTurn(ZERO, 180.0, 0.0, **RT_GEOM)
    out = t.update(turn_counts(90), 0.5)
    assert abs(t.angle_degrees - 90.0) < 1e-9
    assert abs(t.remaining_degrees - 90.0) < 1e-9
    assert not t.done
    assert out == {"LF": -12, "RF": 12, "LR": -12, "RR": 12}


def test_relative_turn_pure_cw_signs():
    t = drive.RelativeTurn(ZERO, -90.0, 0.0, **RT_GEOM)
    out = t.update(turn_counts(-45), 0.5)
    assert abs(t.angle_degrees + 45.0) < 1e-9
    assert out == {"LF": 12, "RF": -12, "LR": 12, "RR": -12}


def test_relative_turn_timeout():
    t = drive.RelativeTurn(ZERO, 90.0, 100.0, timeout_s=2.0, **RT_GEOM)
    t.update(turn_counts(1), 101.0)                            # still inside timeout
    try:
        t.update(turn_counts(2), 102.0)                        # 2 s elapsed, not converged
    except TimeoutError:
        pass
    else:
        raise AssertionError("timeout was not raised")


def test_relative_turn_rejects_bad_input_and_clock():
    for key, value in (
        ("wheel_radius_m", 0.0), ("wheelbase_m", -1.0), ("track_m", float("nan")),
        ("gear_ratio", 0.0), ("max_rpm", 0.0), ("max_rpm", 0.5), ("tolerance_degrees", -0.5),
        ("timeout_s", 0.0), ("counts_per_rev", 0.0),
    ):
        kw = dict(RT_GEOM)
        kw[key] = value
        assert_value_error(lambda kw=kw: drive.RelativeTurn(ZERO, 90.0, 0.0, **kw))
    assert_value_error(lambda: drive.RelativeTurn(ZERO, float("nan"), 0.0, **RT_GEOM))
    assert_value_error(lambda: drive.RelativeTurn(ZERO, 90.0, float("inf"), **RT_GEOM))
    assert_value_error(lambda: drive.RelativeTurn({"LF": 0, "RF": 0}, 90.0, 0.0, **RT_GEOM))
    assert_value_error(lambda: drive.RelativeTurn(
        {"LF": 0, "RF": 0, "LR": 0, "RR": float("nan")}, 90.0, 0.0, **RT_GEOM))

    t = drive.RelativeTurn(ZERO, 90.0, 10.0, **RT_GEOM)
    assert_value_error(lambda: t.update({"LF": 0, "RF": 0, "LR": 0}, 10.1))
    assert_value_error(lambda: t.update({"LF": 0, "RF": 0, "LR": 0, "RR": float("inf")}, 10.1))
    assert_value_error(lambda: t.update(None, 10.1))
    assert_value_error(lambda: t.update(ZERO, float("nan")))
    assert_value_error(lambda: t.update(ZERO, 9.9))            # clock went backwards
    assert t.update(ZERO, 10.1) == {"LF": -12, "RF": 12, "LR": -12, "RR": 12}


def test_relative_turn_zero_target_is_done_immediately():
    t = drive.RelativeTurn(ZERO, 0.0, 5.0, **RT_GEOM)
    assert t.done and t.angle_degrees == 0.0 and t.remaining_degrees == 0.0
    assert t.update(turn_counts(30), 5.1) == ZERO
    assert t.update(turn_counts(90), 5.2) == ZERO and t.done
    inside = drive.RelativeTurn(ZERO, 0.4, 5.0, **RT_GEOM)     # within 0.5 deg
    assert inside.done


def test_relative_turn_done_latches_and_never_restarts():
    t = drive.RelativeTurn(ZERO, 90.0, 0.0, **RT_GEOM)
    assert t.update(turn_counts(89.7), 0.5) == ZERO            # within tolerance
    assert t.done
    assert t.update(turn_counts(120), 1.0) == ZERO             # even past target
    assert t.update(turn_counts(-30), 2.0) == ZERO             # even behind start
    assert t.done


def test_relative_turn_tiny_error_requests_minimum_one_rpm():
    t = drive.RelativeTurn(ZERO, 0.6, 0.0, **RT_GEOM)           # outside 0.5 deg
    assert not t.done
    assert t.update(ZERO, 0.1) == {"LF": -1, "RF": 1, "LR": -1, "RR": 1}
    limited = drive.RelativeTurn(ZERO, 90.0, 0.0, max_rpm=3, **RT_GEOM)
    assert limited.update(ZERO, 0.1) == {"LF": -3, "RF": 3, "LR": -3, "RR": 3}


if __name__ == "__main__":
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"  通过  {name}")
        except Exception as e:  # noqa: BLE001 - report every failing test
            failed += 1
            print(f"  失败  {name}: {type(e).__name__}: {e}")
    print(f"\n{len(tests) - failed}/{len(tests)} 通过")
    sys.exit(1 if failed else 0)
