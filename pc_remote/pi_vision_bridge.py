"""Raspberry Pi 4B <-> STM32 USART2 binary link codec & visual fine-alignment filter.

Protocol parity with Core/Inc/pi_link.h, Core/Src/pi_link.c and Core/Src/app.c:
  - Pi -> STM32 (18 bytes): 0xA5 | 0x01 | Data[15] | 0x5A
  - STM32 -> Pi ( 5 bytes): 0xA5 | 0x02 | 'O' 'K'  | 0x5A
  - Sliding-window resync preserving embedded 0xA5 bytes inside Data[15].
  - USART1 `Q?` reply: Q,last_ok=<0|1>,rejected=<n>,code=<str|->,stack=<d1d2d3>,auto=<0|1>

Also provides pixel-to-body-frame conversion and multi-frame median/jitter-gated
color-matched visual offset filtering for ring / turntable fine alignment.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import re
from statistics import median

from competition_mission import TASK_CODE_LEN, parse_task_code

FRAME_SOF = 0xA5
FRAME_EOF = 0x5A
FRAME_ID_PI_TO_STM32 = 0x01
FRAME_ID_STM32_TO_PI = 0x02
FRAME_PI_LEN = 18
FRAME_DATA_LEN = 15
STM32_ACK_FRAME = bytes((FRAME_SOF, FRAME_ID_STM32_TO_PI, ord("O"), ord("K"), FRAME_EOF))

_Q_REPLY_RE = re.compile(
    r"^Q,last_ok=(?P<last_ok>[01]),rejected=(?P<rejected>\d+),"
    r"code=(?P<code>[^,\r\n]+),stack=(?P<stack>\d{3}),auto=(?P<auto>\d+)$"
)


@dataclass
class PiStreamStats:
    bytes: int = 0
    frames: int = 0
    bad: int = 0
    bad_id: int = 0
    bad_eof: int = 0
    resync: int = 0


@dataclass(frozen=True)
class McuQStatus:
    last_ok: bool
    rejected: int
    code: str | None
    stack: tuple[int, int, int]
    auto: int


def encode_pi_raw_frame(payload: bytes) -> bytes:
    """Encode 1..15 bytes into an 18-byte Pi -> STM32 frame, right-padded with 0x00."""
    if not isinstance(payload, (bytes, bytearray)):
        raise TypeError("payload 必须为 bytes 或 bytearray")
    if len(payload) > FRAME_DATA_LEN:
        raise ValueError(f"载荷长度不能超过 {FRAME_DATA_LEN} 字节，收到 {len(payload)}")
    padded = bytes(payload) + b"\x00" * (FRAME_DATA_LEN - len(payload))
    return bytes((FRAME_SOF, FRAME_ID_PI_TO_STM32)) + padded + bytes((FRAME_EOF,))


def encode_pi_task_frame(task_code: str | bytes, *, validate: bool = True) -> bytes:
    """Encode a 15-byte competition task code into an 18-byte Pi -> STM32 binary frame."""
    if isinstance(task_code, (bytes, bytearray)):
        code_str = bytes(task_code).decode("ascii")
    elif isinstance(task_code, str):
        code_str = task_code
    else:
        raise TypeError("task_code 必须为 str 或 bytes")

    if len(code_str) != TASK_CODE_LEN:
        raise ValueError(f"任务码长度必须为 {TASK_CODE_LEN}，收到 {len(code_str)}")
    if validate:
        parse_task_code(code_str)
    return encode_pi_raw_frame(code_str.encode("ascii"))


def decode_stm32_ack(frame: bytes) -> bool:
    """Return True iff `frame` is the exact 5-byte STM32 -> Pi OK ACK frame."""
    return bytes(frame) == STM32_ACK_FRAME


def extract_stm32_acks(stream: bytes) -> tuple[int, bytes]:
    """Count exact 5-byte OK ACK frames in a byte stream and return (count, trailing_tail)."""
    data = bytes(stream)
    count = 0
    idx = 0
    n = len(data)
    while idx < n:
        pos = data.find(bytes((FRAME_SOF,)), idx)
        if pos < 0:
            return count, b""
        if n - pos < len(STM32_ACK_FRAME):
            return count, data[pos:]
        if data[pos : pos + len(STM32_ACK_FRAME)] == STM32_ACK_FRAME:
            count += 1
            idx = pos + len(STM32_ACK_FRAME)
        else:
            idx = pos + 1
    return count, b""


class PiStreamDecoder:
    """Sliding-window decoder matching Core/Src/pi_link.c byte-for-byte."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.stats = PiStreamStats()

    def reset(self) -> None:
        self._buf.clear()
        self.stats = PiStreamStats()

    def feed(self, data: bytes) -> list[bytes]:
        """Feed arbitrary chunk sizes and return all valid 15-byte payloads extracted."""
        accepted: list[bytes] = []
        for b in data:
            self.stats.bytes += 1
            if not self._buf and b != FRAME_SOF:
                continue
            self._buf.append(b)
            if len(self._buf) < FRAME_PI_LEN:
                continue

            id_ok = self._buf[1] == FRAME_ID_PI_TO_STM32
            eof_ok = self._buf[FRAME_PI_LEN - 1] == FRAME_EOF
            if id_ok and eof_ok:
                self.stats.frames += 1
                accepted.append(bytes(self._buf[2 : 2 + FRAME_DATA_LEN]))
                self._buf.clear()
                continue

            self.stats.bad += 1
            if not id_ok:
                self.stats.bad_id += 1
            if not eof_ok:
                self.stats.bad_eof += 1

            # Mirror pi_link.c: scan index 1..17 for next SOF and shift remaining tail forward.
            next_sof = -1
            for k in range(1, FRAME_PI_LEN):
                if self._buf[k] == FRAME_SOF:
                    next_sof = k
                    break
            if next_sof >= 0:
                del self._buf[:next_sof]
                self.stats.resync += 1
            else:
                self._buf.clear()
        return accepted


def parse_mcu_q_reply(line: str) -> McuQStatus:
    """Parse STM32 USART1 `Q?` response line (`App_ReportTask`)."""
    stripped = line.strip()
    m = _Q_REPLY_RE.match(stripped)
    if not m:
        raise ValueError(f"无法解析 MCU Q? 应答：{line!r}")
    code_raw = m.group("code")
    stack_str = m.group("stack")
    return McuQStatus(
        last_ok=(m.group("last_ok") == "1"),
        rejected=int(m.group("rejected")),
        code=None if code_raw == "-" else code_raw,
        stack=(int(stack_str[0]), int(stack_str[1]), int(stack_str[2])),
        auto=int(m.group("auto")),
    )


@dataclass(frozen=True)
class CameraModel:
    """Linearized overhead/front camera pixel -> robot body-frame mm projection."""

    mm_per_px_x: float
    mm_per_px_y: float
    cx_px: float
    cy_px: float
    mount_offset_x_mm: float = 0.0
    mount_offset_y_mm: float = 0.0
    swap_xy: bool = False
    invert_x: bool = False
    invert_y: bool = False


def camera_pixel_to_body_mm(u_px: float, v_px: float, model: CameraModel) -> tuple[float, float]:
    """Convert target pixel (u, v) to robot body-frame offset (dx_mm, dy_mm)."""
    if model.mm_per_px_x <= 0.0 or model.mm_per_px_y <= 0.0:
        raise ValueError("相机比例尺 mm_per_px 必须为正数")
    du = u_px - model.cx_px
    dv = v_px - model.cy_px
    if model.swap_xy:
        du, dv = dv, du
    dx = du * model.mm_per_px_x
    dy = dv * model.mm_per_px_y
    if model.invert_x:
        dx = -dx
    if model.invert_y:
        dy = -dy
    return dx + model.mount_offset_x_mm, dy + model.mount_offset_y_mm


@dataclass(frozen=True)
class VisualDetection:
    timestamp_s: float
    color: int
    dx_mm: float
    dy_mm: float
    confidence: float
    area_px: float = 0.0


@dataclass(frozen=True)
class VisualAlignConfig:
    min_confidence: float = 0.60
    window_size: int = 5
    min_samples: int = 3
    max_age_s: float = 0.40
    max_jitter_mm: float = 3.5
    max_jump_mm: float = 45.0
    deadband_mm: float = 1.5
    max_correction_mm: float = 60.0


@dataclass(frozen=True)
class VisualAlignResult:
    valid: bool
    locked: bool
    dx_mm: float
    dy_mm: float
    spread_mm: float
    samples: int
    reason: str


class VisualOffsetFilter:
    """Multi-frame median filter with outlier, staleness and jitter-lock gating."""

    def __init__(self, target_color: int, config: VisualAlignConfig | None = None) -> None:
        if target_color not in (1, 2, 3, 4, 5, 6):
            raise ValueError(f"目标颜色必须在 1..6 之间：{target_color}")
        self.target_color = target_color
        self.config = config or VisualAlignConfig()
        self._window: deque[VisualDetection] = deque(maxlen=self.config.window_size)
        self.rejected_color = 0
        self.rejected_confidence = 0
        self.rejected_jump = 0

    def reset(self, target_color: int | None = None) -> None:
        if target_color is not None:
            if target_color not in (1, 2, 3, 4, 5, 6):
                raise ValueError(f"目标颜色必须在 1..6 之间：{target_color}")
            self.target_color = target_color
        self._window.clear()

    def _prune_stale(self, now_s: float) -> None:
        cutoff = now_s - self.config.max_age_s
        while self._window and self._window[0].timestamp_s < cutoff:
            self._window.popleft()

    def push(self, det: VisualDetection) -> bool:
        """Accept a detection if color, confidence, finite coords and jump gate pass."""
        if not (
            math.isfinite(det.timestamp_s)
            and math.isfinite(det.dx_mm)
            and math.isfinite(det.dy_mm)
            and math.isfinite(det.confidence)
        ):
            self.rejected_confidence += 1
            return False
        if det.color != self.target_color:
            self.rejected_color += 1
            return False
        if det.confidence < self.config.min_confidence:
            self.rejected_confidence += 1
            return False

        self._prune_stale(det.timestamp_s)
        if self._window:
            med_x = median(d.dx_mm for d in self._window)
            med_y = median(d.dy_mm for d in self._window)
            jump = math.hypot(det.dx_mm - med_x, det.dy_mm - med_y)
            if jump > self.config.max_jump_mm:
                self.rejected_jump += 1
                return False

        self._window.append(det)
        return True

    def estimate(self, now_s: float) -> VisualAlignResult:
        """Compute median-filtered body-frame offset and lock verdict at `now_s`."""
        self._prune_stale(now_s)
        n = len(self._window)
        if n == 0:
            return VisualAlignResult(False, False, 0.0, 0.0, float("inf"), 0, "no_samples")

        xs = [d.dx_mm for d in self._window]
        ys = [d.dy_mm for d in self._window]
        med_x = float(median(xs))
        med_y = float(median(ys))
        spread = max(math.hypot(x - med_x, y - med_y) for x, y in zip(xs, ys))

        dx_out = 0.0 if abs(med_x) < self.config.deadband_mm else med_x
        dy_out = 0.0 if abs(med_y) < self.config.deadband_mm else med_y
        norm = math.hypot(dx_out, dy_out)
        if norm > self.config.max_correction_mm and norm > 1e-9:
            scale = self.config.max_correction_mm / norm
            dx_out *= scale
            dy_out *= scale

        if n < self.config.min_samples:
            return VisualAlignResult(True, False, dx_out, dy_out, spread, n, "warming_up")
        if spread > self.config.max_jitter_mm:
            return VisualAlignResult(True, False, dx_out, dy_out, spread, n, "jitter_high")
        return VisualAlignResult(True, True, dx_out, dy_out, spread, n, "locked")
