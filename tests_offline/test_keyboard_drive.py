"""键盘开车的测试，不需要单片机：python test_keyboard_drive.py

用假串口桥记录发出去的 CAN 帧，核对每个按键组合对应的四个电机指令。
"""
import os
import sys
import tempfile
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import drive  # noqa: E402
import x42s  # noqa: E402


class FakeBridge:
    """记录 send() 的假串口桥，接口和 x42s.SlcanBridge 一致。"""

    def __init__(self):
        self.frames = []
        self.lock = threading.Lock()
        self.on_frame = None
        self.alive = True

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
        cfg.reverse["LF"] = True
        cfg.save(path)
        back = drive.DriveConfig.load(path)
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
    last_seen = motor.last_seen
    ctrl._on_frame(tx_id, bytes([0x36, 2, 0, 0, 0, 0, x42s.CHECK]))
    assert motor.position == -65536 and motor.last_seen == last_seen


def test_set_targets_sends_immediately_only_changes():
    br, ctrl = make_ctrl()
    ctrl.set_targets({3: 40, 2: -40})
    assert br.speed_frames() == [(3, 40), (2, -40)]
    br.clear()
    ctrl.set_targets({3: 40, 2: -40})               # 没变化 -> 不重复发
    assert br.speed_frames() == []
    ctrl.set_targets({3: 0})
    assert br.speed_frames() == [(3, 0)] and ctrl.motors[3].zero_resends == 3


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


# --------------------------------------------------------------- GUI smoke
def test_gui_drives_motors():
    import tkinter as tk
    import keyboard_drive as kd

    d = tempfile.mkdtemp(dir=os.path.dirname(os.path.abspath(__file__)))
    kd.CONFIG_PATH = os.path.join(d, "drive_config.json")   # 不碰真实配置
    root = tk.Tk()
    try:
        app = kd.App(root)
        held = set()
        app.keys.actions = lambda: set(held)
        app.keys.focused = lambda: True
        br, ctrl = make_ctrl()
        app.bridge, app.ctrl = br, ctrl

        app._drive()                                  # 锁定状态：按键不起作用
        held.add("forward")
        app.active = app.keys.actions()
        app._drive()
        assert br.speed_frames() == [], br.speed_frames()

        app.toggle_arm()                              # 解锁（会补发使能）
        assert app.armed
        br.clear()
        app.tick()                                    # 按住 W
        got = dict(br.speed_frames())
        assert got == {2: 40, 3: -40, 1: 40, 4: -40}, got

        br.clear()
        held.clear()                                  # 松手 -> 四个都发 0
        app.tick()
        assert dict(br.speed_frames()) == {3: 0, 2: 0, 4: 0, 1: 0}

        held.add("left")
        app.set_gear(2)                               # 3 档 80 RPM
        br.clear()
        app.tick()
        assert dict(br.speed_frames()) == {2: -80, 3: -80, 1: 80, 4: 80}

        br.clear()
        app.emergency_stop()                          # 空格：FE 立即停止 + 锁定
        assert not app.armed
        assert sorted(m for m, d in br.frames if d[:2] == b"\xfe\x98") == [1, 2, 3, 4]

        br.clear()
        held.clear()
        app.test_one("LF")                            # 单轮测试只转左前
        app.tick()
        assert br.speed_frames() == [(2, app.cfg.gears[0])]
        app.test_wheel = ("LF", 0)                    # 时间到 -> 停
        br.clear()
        app.tick()
        assert dict(br.speed_frames()) == {2: 0}

        app.var_rev["LF"].set(True)                   # 勾“反向”立即生效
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
    try:
        app=kd.App(root)
        bridge,ctrl=make_ctrl()
        bridge.sensor_supported=True
        bridge.telemetry=TelemetryStore()
        bridge.telemetry.accept(PACKET+' fe=0')
        app.bridge,app.ctrl=bridge,ctrl
        app.keys.actions=lambda:{'forward'}
        app.keys.focused=lambda:True
        app.toggle_arm()
        bridge.clear()
        app.tick()
        assert dict(bridge.speed_frames())=={2:40,3:-40,1:40,4:-40}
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
        app.tick()
        assert app.imu_panel.labels['accel'].cget('text')=='--'
        assert bridge.speed_frames()==[]  # Sensor invalidity does not change remote targets.
        app.emergency_stop()
        assert not app.armed
        assert sorted(mid for mid,d in bridge.frames if d[:2]==b'\xfe\x98')==[1,2,3,4]
    finally:
        if ctrl is not None:
            ctrl._running=False
            thread=getattr(ctrl,'_thread',None)
            if thread is not None:thread.join(timeout=1)
        root.destroy()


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
