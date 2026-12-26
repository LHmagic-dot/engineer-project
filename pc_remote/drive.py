"""键盘驾驶的纯逻辑：按键 -> 车体速度 -> 麦克纳姆四轮转速。不依赖界面和串口，可单独测试。

车体坐标：前 +x，左 +y，逆时针 +wz。标准 X 型滚子布局（俯视滚子连线呈 X）下：
    左前 = vx - vy - w      右前 = vx + vy + w
    左后 = vx + vy - w      右后 = vx - vy + w
其中 w = 旋转比例 × wz。正值表示"让车往前滚"的方向。

电机正转方向和轮子前滚方向的关系取决于装配（左右两侧通常相反），
所以每个轮子单独有一个"反向"开关，第一次使用时架空校准。
"""
import json
import math
import os
from dataclasses import asdict, dataclass, field

# 轮位 -> 电机 CAN ID（俯视，车头朝上）
WHEELS = ("LF", "RF", "LR", "RR")
WHEEL_ID = {"LF": 2, "RF": 3, "LR": 1, "RR": 4}
WHEEL_NAME = {"LF": "左前", "RF": "右前", "LR": "左后", "RR": "右后"}

# 动作 -> (vx, vy, wz) 方向
ACTIONS = {
    "forward": (1, 0, 0),
    "back": (-1, 0, 0),
    "left": (0, 1, 0),
    "right": (0, -1, 0),
    "ccw": (0, 0, 1),
    "cw": (0, 0, -1),
}

# 按键 -> 动作。左手 WASD 平移 + QE 原地转；方向键：上下前后、左右转向（像开车）
KEY_ACTIONS = {
    "w": "forward", "s": "back", "a": "left", "d": "right", "q": "ccw", "e": "cw",
    "up": "forward", "down": "back", "left": "ccw", "right": "cw",
}

# Windows 虚拟键码，用于直接读取物理按键状态
VK = {"w": 0x57, "s": 0x53, "a": 0x41, "d": 0x44, "q": 0x51, "e": 0x45,
      "up": 0x26, "down": 0x28, "left": 0x25, "right": 0x27}


@dataclass
class DriveConfig:
    gears: list = field(default_factory=lambda: [20, 40, 80])  # 1/2/3 档电机转速 RPM
    max_rpm: int = 120             # 任何一个电机的转速上限
    rot_ratio: float = 0.6         # 原地旋转相对平移的强度
    acc: int = 10                  # 张大头加速度档 1-255，越大起步越猛
    strafe_swap: bool = False      # 按 A 却往右走时勾上（滚子布局和公式镜像）
    reverse: dict = field(default_factory=lambda: {"LF": False, "RF": True,
                                                   "LR": False, "RR": True})

    strafe_rpm: int = 40          # 横移分量上限，仍受档位和单轮上限约束
    strafe_a_pct: int = 0        # 单按 A 时附加前进量，占横移量的百分比
    strafe_d_pct: int = 0        # 单按 D 同理，正值向车头，负值向车尾

    @classmethod
    def load(cls, path):
        cfg = cls()
        try:
            with open(path, encoding="utf-8") as f:
                data = json.load(f)
        except (OSError, ValueError):
            return cfg
        for key in ("gears", "max_rpm", "rot_ratio", "acc", "strafe_swap",
                    "strafe_rpm", "strafe_a_pct", "strafe_d_pct"):
            if key in data:
                setattr(cfg, key, data[key])
        if isinstance(data.get("reverse"), dict):
            for w in WHEELS:
                if w in data["reverse"]:
                    cfg.reverse[w] = bool(data["reverse"][w])
        try:
            cfg.clamp()
        except (TypeError, ValueError):   # 文件被手改坏了：整体回到默认值
            return cls()
        return cfg

    def clamp(self):
        try:
            gears = [int(g) for g in self.gears][:3]
        except (TypeError, ValueError):
            gears = []
        gears += DriveConfig().gears[len(gears):]
        self.max_rpm = max(5, min(600, int(self.max_rpm)))
        self.gears = [max(1, min(self.max_rpm, g)) for g in gears]
        self.rot_ratio = max(0.1, min(1.0, float(self.rot_ratio)))
        self.acc = max(1, min(255, int(self.acc)))
        self.strafe_swap = bool(self.strafe_swap)
        for key, low, high, default in (('strafe_rpm', 5, 120, 40),
                                        ('strafe_a_pct', -12, 12, 0),
                                        ('strafe_d_pct', -12, 12, 0)):
            value = getattr(self, key)
            setattr(self, key, value if type(value) is int and low <= value <= high else default)

    def save(self, path):
        self.clamp()
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(asdict(self), f, ensure_ascii=False, indent=2)
        os.replace(tmp, path)


def axes_from_actions(active):
    """当前按住的动作集合 -> (vx, vy, wz)，每个分量 -1/0/1；相反方向同时按住则抵消。"""
    vx = vy = wz = 0
    for a in active:
        dx, dy, dw = ACTIONS[a]
        vx += dx
        vy += dy
        wz += dw
    clip = lambda v: max(-1, min(1, v))
    return clip(vx), clip(vy), clip(wz)


def wheel_speeds(vx, vy, wz, speed, cfg):
    """车体速度 -> 四轮"前滚"转速 RPM（轮位为键）。

    先按公式算出各轮比例：峰值超过 1 时（斜着走、边走边转）最大的一个缩放到 speed，
    其余等比例缩小，这样方向不变形，任何一个轮子都不超过 speed；
    横移分量还受独立上限约束，斜行和转弯等比缩放。纯 A/D 支持独立前后微调。
    纯旋转保持 rot_ratio，不放大到满速。
    """
    pure_lateral = vy and not vx and not wz
    if pure_lateral:
        trim = cfg.strafe_a_pct if vy > 0 else cfg.strafe_d_pct
        vx = abs(vy) * trim / 100.0
    if cfg.strafe_swap:
        vy = -vy
    w = cfg.rot_ratio * wz
    raw = {
        "LF": vx - vy - w,
        "RF": vx + vy + w,
        "LR": vx + vy - w,
        "RR": vx - vy + w,
    }
    peak = max(abs(v) for v in raw.values())
    if peak < 1e-9:
        return {k: 0 for k in WHEELS}
    speed = min(speed, cfg.max_rpm)
    # 留出微调余量，只降低较慢一对轮子的请求，不提高另一对。
    if pure_lateral:
        speed = min(speed, cfg.strafe_rpm)
    scale = speed / max(1.0, peak)
    if vy:
        scale = min(scale, cfg.strafe_rpm / abs(vy))
    return {k: int(round(v * scale)) for k, v in raw.items()}


def motor_targets(speeds, cfg):
    """四轮前滚转速 -> {电机 ID: 下发给电机的 RPM}，按校准结果翻转方向。"""
    return {WHEEL_ID[k]: (-v if cfg.reverse[k] else v) for k, v in speeds.items()}


class WheelTrajectory:
    """四轮转速命令的三级一阶滤波串联整形器（不是 PID，也不回读电机）。

    每个轮子维护三级串联滤波状态 (x1, x2, x3)，每级时间常数都是 tau：
        x1' = (u - x1) / tau
        x2' = (x1 - x2) / tau
        x3' = (x2 - x3) / tau
    这三个量都是经过不同级数低通滤波的转速状态，不是位置、速度、加速度。对外输出
    取 x3：它是整形后的转速目标，x3 的一阶导数是加速度，二阶导数是加加速度（jerk）。

    每个控制拍内假设目标转速 u 不变，按实际时间间隔用精确零阶保持解推进。

        h = dt / tau
        a = x1 - u, b = x2 - u, c = x3 - u
        x1 = u + a * exp(-h)
        x2 = u + (b + a*h) * exp(-h)
        x3 = u + (c + b*h + a*h*h/2) * exp(-h)

    EN1 确认静止后的直行起步可调用 prime_straight_start()。它预置第一级最多 20 RPM，
    保持初始输出和加速度为零。该次初始化会改变初始 jerk，运行中换向不会再次预置。

    每次 update() 先用"上一个目标"推进经过的时间，再接受新目标，所以换向/换挡时
    x1、x2、x3 都不会跳变；输出 x3、加速度 x3' 和 jerk x3'' 连续，只有 x3''' 在
    目标切换处跳变。四个轮子共用同一个时间基准和 tau（0.12 s），整形是线性的，目标
    成比例时输出（取整前）也成比例；正目标序列的精确解单调逼近目标、不会超调，所以
    取整前输出不会超过历史请求范围的上下界。

    收敛是渐近的：剩余误差按 exp(-t/tau) 乘以二次多项式衰减。稳定时间取决于目标
    幅值和 tau，不能用固定时间断言："0.5 s 内一定小于 1 RPM" 并不成立；例如目标
    120 RPM、tau=0.12 s 时，0.5 s 后仍相差约 25.8 RPM。Emm 速度指令只有 1 RPM
    分辨率，内部状态始终是 float，只在 update() 输出时四舍五入成整数 RPM，亚 RPM
    的余量会被量化掉。

    这只是命令整形，用来避免阶跃和换向冲击；它不测量轮速、不补偿打滑，不能证明
    四轮严格直线行驶，也不能替代 PID 或现场标定。

    update(targets, now)：targets 是四轮请求 RPM；第一次调用只建立时间基准并返回
    全 0。时间倒退、非有限输入、或相邻两拍间隔超过 0.25 s 时抛 ValueError，调用方
    应锁定并急停。reset(now) 清空目标和全部状态。
    """

    def __init__(self, tau=0.12, wheels=WHEELS):
        tau = float(tau)
        if not math.isfinite(tau) or tau <= 0:
            raise ValueError("tau must be a positive finite number")
        self.tau = tau
        self.wheels = tuple(wheels)
        self._now = None
        self._clear()

    def _clear(self):
        self._target = {w: 0.0 for w in self.wheels}
        self._x1 = {w: 0.0 for w in self.wheels}
        self._x2 = {w: 0.0 for w in self.wheels}
        self._x3 = {w: 0.0 for w in self.wheels}

    def reset(self, now):
        """丢掉目标与整形状态，并把时间基准设为 now。"""
        now = float(now)
        if not math.isfinite(now):
            raise ValueError("now must be finite")
        self._clear()
        self._now = now

    def prime_straight_start(self):
        """Start up to 20 RPM through two stages, the remainder through three.

        Set only the internal first stage. Output and its initial slope are
        still zero. With a constant request this is a sum of two monotone
        step responses. Subsequent changes use the same continuous states.
        """
        if (self._now is None or any(any(stage.values()) for stage in
                                     (self._x1, self._x2, self._x3))
                or len(set(self._target.values())) != 1
                or not all(20 <= abs(v) <= 120 for v in self._target.values())):
            raise ValueError("straight launch requires rest and equal 20..120 RPM targets")
        for w in self.wheels:
            self._x1[w] = math.copysign(20., self._target[w])

    def resume_from(self, speeds, targets, now):
        """从实际已发送的速度继续整形，避免切换时跳到未受限的内部轨迹。"""
        self.reset(now)
        for w in self.wheels:
            self._x1[w] = self._x2[w] = self._x3[w] = float(speeds[w])
            self._target[w] = float(targets[w])

    def update(self, targets, now):
        """推进到 now 并返回四轮整形后的整数 RPM。"""
        try:
            now = float(now)
        except (TypeError, ValueError):
            raise ValueError("now must be a finite number")
        if not math.isfinite(now):
            raise ValueError("now must be finite")
        try:
            values = {w: float(targets[w]) for w in self.wheels}
        except (TypeError, KeyError, ValueError):
            raise ValueError("targets must provide a finite RPM for every wheel")
        if any(not math.isfinite(v) for v in values.values()):
            raise ValueError("targets must be finite")

        if self._now is None:
            # 第一次调用：只建立时间基准并记下目标，输出保持为零。
            self._target = values
            self._now = now
            return {w: 0 for w in self.wheels}

        dt = now - self._now
        if dt < 0:
            raise ValueError("now went backwards")
        if dt > 0.25:
            raise ValueError("trajectory clock gap exceeds 0.25 s")

        h = dt / self.tau
        decay = math.exp(-h)
        for w in self.wheels:
            target = self._target[w]
            a = self._x1[w] - target
            b = self._x2[w] - target
            c = self._x3[w] - target
            self._x1[w] = target + a * decay
            self._x2[w] = target + (b + a * h) * decay
            self._x3[w] = target + (c + b * h + a * h * h / 2.0) * decay
        self._target = values
        self._now = now
        return {w: int(round(self._x3[w])) for w in self.wheels}


class RelativeTurn:
    """纯编码器相对角度转向原语，不读写硬件，也不复位电机计数器。

    以 start_counts（LF/RF/LR/RR，已归一化为"向前滚"为正）为基准，按轮径、
    轴距、轮距和减速比把编码器计数换算成几何车体偏航角。目标角度保留符号且
    不做 360° 回绕。这里只是几何编码器估计，实际地面角度仍需外部测量标定。

    update() 返回四轮"向前滚"目标 RPM（{-rpm,+rpm,-rpm,+rpm}）。调用方在
    未完成时应把输出送进 WheelTrajectory 整形，完成时立即下发全零。转速环是
    低带宽比例项（2.0 × 剩余弧度），只负责把车转到位，不是 PID 位置环。
    """

    def __init__(self, start_counts, target_degrees, now, wheel_radius_m,
                 wheelbase_m, track_m, gear_ratio, max_rpm=12.0,
                 tolerance_degrees=0.5, timeout_s=12.0, counts_per_rev=65536.0):
        self._radius = self._positive(wheel_radius_m, "wheel_radius_m")
        self._wheelbase = self._positive(wheelbase_m, "wheelbase_m")
        self._track = self._positive(track_m, "track_m")
        self._gear_ratio = self._positive(gear_ratio, "gear_ratio")
        self._max_rpm = self._positive(max_rpm, "max_rpm")
        if self._max_rpm < 1.0:
            raise ValueError("max_rpm must support the 1 RPM Emm command resolution")
        self._tolerance = self._positive(tolerance_degrees, "tolerance_degrees")
        self._timeout = self._positive(timeout_s, "timeout_s")
        self._counts_per_rev = self._positive(counts_per_rev, "counts_per_rev")
        self._target = self._finite(target_degrees, "target_degrees")
        self._start_now = self._now = self._finite(now, "now")
        start = self._counts(start_counts)
        self._start_counts = {w: start[w] for w in WHEELS}
        self._angle = 0.0
        self._done = abs(self._target) <= self._tolerance

    @staticmethod
    def _finite(value, name):
        try:
            value = float(value)
        except (TypeError, ValueError):
            raise ValueError(f"{name} must be a finite number")
        if not math.isfinite(value):
            raise ValueError(f"{name} must be a finite number")
        return value

    @classmethod
    def _positive(cls, value, name):
        value = cls._finite(value, name)
        if value <= 0:
            raise ValueError(f"{name} must be positive")
        return value

    @staticmethod
    def _counts(counts):
        try:
            values = {w: float(counts[w]) for w in WHEELS}
        except (TypeError, KeyError, ValueError):
            raise ValueError("counts must provide a finite count for every wheel")
        if any(not math.isfinite(v) for v in values.values()):
            raise ValueError("counts must be finite")
        return values

    def _estimate(self, counts):
        """Counts -> body yaw (rad), using only geometry from the start pose."""
        per_count = 2.0 * math.pi / self._counts_per_rev / self._gear_ratio
        a = {w: (counts[w] - self._start_counts[w]) * per_count for w in WHEELS}
        half_span = (self._wheelbase + self._track) / 2.0
        return self._radius * (-a["LF"] + a["RF"] - a["LR"] + a["RR"]) / (4.0 * half_span)

    @property
    def angle_degrees(self):
        """Geometric encoder estimate of body yaw since start (CCW positive)."""
        return self._angle

    @property
    def remaining_degrees(self):
        """Signed target minus current estimate; never wrapped by 360."""
        return self._target - self._angle

    @property
    def done(self):
        """True once the target tolerance was reached; latches until discarded."""
        return self._done

    def update(self, counts, now):
        """Validate one encoder/clock sample and return four requested wheel RPM."""
        counts = self._counts(counts)
        now = self._finite(now, "now")
        if now < self._now:
            raise ValueError("now went backwards")
        self._now = now
        self._angle = math.degrees(self._estimate(counts))
        if self._done:
            return {w: 0 for w in WHEELS}
        remaining = self._target - self._angle
        if abs(remaining) <= self._tolerance:
            self._done = True
            return {w: 0 for w in WHEELS}
        if now - self._start_now >= self._timeout:
            raise TimeoutError("relative turn timed out")
        half_span = (self._wheelbase + self._track) / 2.0
        yaw_rate = 2.0 * math.radians(remaining)
        raw = half_span / self._radius * yaw_rate * 60.0 / (2.0 * math.pi)
        magnitude = min(abs(raw), self._max_rpm)
        if magnitude < 1.0:                       # integer RPM cannot resolve below one
            magnitude = 1.0
        rpm = int(round(magnitude))
        if rpm < 1:
            rpm = 1
        if rpm > self._max_rpm:
            rpm = int(self._max_rpm)
        rpm = int(math.copysign(rpm, raw))
        return {"LF": -rpm, "RF": rpm, "LR": -rpm, "RR": rpm}

