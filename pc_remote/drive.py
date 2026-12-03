"""键盘驾驶的纯逻辑：按键 -> 车体速度 -> 麦克纳姆四轮转速。不依赖界面和串口，可单独测试。

车体坐标：前 +x，左 +y，逆时针 +wz。标准 X 型滚子布局（俯视滚子连线呈 X）下：
    左前 = vx - vy - w      右前 = vx + vy + w
    左后 = vx + vy - w      右后 = vx - vy + w
其中 w = 旋转比例 × wz。正值表示"让车往前滚"的方向。

电机正转方向和轮子前滚方向的关系取决于装配（左右两侧通常相反），
所以每个轮子单独有一个"反向"开关，第一次使用时架空校准。
"""
import json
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

    @classmethod
    def load(cls, path):
        cfg = cls()
        try:
            with open(path, encoding="utf-8") as f:
                data = json.load(f)
        except (OSError, ValueError):
            return cfg
        for key in ("gears", "max_rpm", "rot_ratio", "acc", "strafe_swap"):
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
    峰值不超过 1 时（前进/后退、平移、原地旋转）各轮直接乘以 speed，
    保留 rot_ratio 等比例关系，不会把纯旋转放大到满速。
    """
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
    if peak > 1:
        return {k: int(round(v / peak * speed)) for k, v in raw.items()}
    return {k: int(round(v * speed)) for k, v in raw.items()}


def motor_targets(speeds, cfg):
    """四轮前滚转速 -> {电机 ID: 下发给电机的 RPM}，按校准结果翻转方向。"""
    return {WHEEL_ID[k]: (-v if cfg.reverse[k] else v) for k, v in speeds.items()}
