"""Keyless autonomous OPS50 + encoder translation and pose navigator.

Decouples PrecisionLine (`ops-wheel-precision-v2`) from held keyboard keys so
autonomous competition stages can execute arbitrary bounded translations and
multi-segment body-frame moves while retaining every live safety interlock:
  - stationary pre-start & coherent 4-wheel encoder verification,
  - proportional time limit (< 15 s competition standstill rule),
  - cross-track, heading, ground-speed and wheel-travel bounds,
  - post-arrival 200 ms OPS + fresh 4-wheel encoder standstill confirmation,
  - inter-segment OPS residual re-projection to cancel prior leg overshoot.

Pure computation; owns no serial port, timer thread or motor writer.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math

import drive
import ops_guard
from heading_assist import angle, feedback
from line_assist import ZERO
from line_monitor import course, name, project, world_vector
from ops_display import cadence
from ops_turn import TurnRunner
from precision_line import PrecisionLine
from race_line import MM_PER_RPM_S, request_rpm, valid as race_valid
from v59_kinematics import (
    ArmPosture,
    ChassisDynamicsLimits,
    compute_arm_coupled_limits,
    regen_braking_scale,
)
from wheel_sync import WheelSync

MIN_SEGMENT_MM = 100.0
MAX_SEGMENT_MM = 2200.0
MAX_SEGMENT_TIME_S = 13.5  # Strictly below 15 s competition standstill limit.

DIRECTION_KEYS = {
    "forward": frozenset({"forward"}),
    "back": frozenset({"back"}),
    "left": frozenset({"left"}),
    "right": frozenset({"right"}),
    "forward_left": frozenset({"forward", "left"}),
    "forward_right": frozenset({"forward", "right"}),
    "back_left": frozenset({"back", "left"}),
    "back_right": frozenset({"back", "right"}),
}


@dataclass(frozen=True)
class PlannedSegment:
    direction: str
    keys: frozenset[str]
    distance_mm: float


def normalize_direction(direction: str | frozenset[str] | set[str]) -> tuple[str, frozenset[str]]:
    if isinstance(direction, str):
        if direction not in DIRECTION_KEYS:
            raise ValueError(f"不支持的移动方向：{direction!r}")
        return direction, DIRECTION_KEYS[direction]
    keys = frozenset(direction)
    for label, preset in DIRECTION_KEYS.items():
        if keys == preset:
            return label, keys
    raise ValueError(f"不支持的动作集合：{sorted(keys)}")


def _split_axis(
    distance_mm: float,
    pos_dir: str,
    neg_dir: str,
    *,
    min_segment_mm: float,
    max_segment_mm: float,
) -> tuple[list[PlannedSegment], float]:
    mag = abs(distance_mm)
    if mag < min_segment_mm:
        return [], float(distance_mm)
    direction = pos_dir if distance_mm >= 0 else neg_dir
    keys = DIRECTION_KEYS[direction]
    count = max(1, math.ceil(mag / max_segment_mm))
    chunk = mag / count
    if chunk < min_segment_mm:
        return [], float(distance_mm)
    segs = [PlannedSegment(direction, keys, round(chunk, 3)) for _ in range(count)]
    return segs, 0.0


def plan_body_segments(
    forward_mm: float,
    left_mm: float,
    *,
    prefer_cardinal: bool = True,
    min_segment_mm: float = MIN_SEGMENT_MM,
    max_segment_mm: float = MAX_SEGMENT_MM,
) -> tuple[list[PlannedSegment], tuple[float, float]]:
    """Decompose a body-frame target (forward_mm, left_mm) into executable legs.

    Defaults to cardinal Manhattan legs (forward/back first, then left/right)
    to avoid the 2-wheel diagonal traction asymmetry on a rigid Mecanum frame.
    Any axis component smaller than `min_segment_mm` is returned in
    `residual_mm = (res_forward_mm, res_left_mm)` for fine docking.
    """
    if not (math.isfinite(forward_mm) and math.isfinite(left_mm)):
        raise ValueError("目标位移必须为有限实数")
    if not (MIN_SEGMENT_MM <= min_segment_mm <= max_segment_mm <= MAX_SEGMENT_MM):
        raise ValueError("分段距离范围无效")

    if not prefer_cardinal and abs(forward_mm) >= min_segment_mm and abs(left_mm) >= min_segment_mm:
        diag_comp = min(abs(forward_mm), abs(left_mm))
        diag_dist = diag_comp * math.sqrt(2.0)
        if diag_dist >= min_segment_mm:
            f_dir = "forward" if forward_mm >= 0 else "back"
            l_dir = "left" if left_mm >= 0 else "right"
            diag_name = f"{f_dir}_{l_dir}"
            diag_segs, _ = _split_axis(
                diag_dist,
                diag_name,
                diag_name,
                min_segment_mm=min_segment_mm,
                max_segment_mm=max_segment_mm,
            )
            rem_f = forward_mm - math.copysign(diag_comp, forward_mm)
            rem_l = left_mm - math.copysign(diag_comp, left_mm)
            f_segs, res_f = _split_axis(
                rem_f, "forward", "back", min_segment_mm=min_segment_mm, max_segment_mm=max_segment_mm
            )
            l_segs, res_l = _split_axis(
                rem_l, "left", "right", min_segment_mm=min_segment_mm, max_segment_mm=max_segment_mm
            )
            return diag_segs + f_segs + l_segs, (round(res_f, 3), round(res_l, 3))

    f_segs, res_f = _split_axis(
        forward_mm, "forward", "back", min_segment_mm=min_segment_mm, max_segment_mm=max_segment_mm
    )
    l_segs, res_l = _split_axis(
        left_mm, "left", "right", min_segment_mm=min_segment_mm, max_segment_mm=max_segment_mm
    )
    return f_segs + l_segs, (round(res_f, 3), round(res_l, 3))


class SegmentRunner:
    """Autonomous single-segment controller reusing PrecisionLine.translate()."""

    def __init__(
        self,
        direction: str | frozenset[str] | set[str],
        distance_mm: float,
        *,
        heading: PrecisionLine | None = None,
        sync: WheelSync | None = None,
        planner: drive.WheelTrajectory | None = None,
        max_cross_mm: float = 26.0,
        max_yaw_deg: float = 2.45,
        settle_timeout_s: float = 2.1,
        arm_posture: ArmPosture | None = None,
        dynamics: ChassisDynamicsLimits | None = None,
    ):
        self.direction, self.keys = normalize_direction(direction)
        if not math.isfinite(distance_mm) or not (MIN_SEGMENT_MM <= distance_mm <= MAX_SEGMENT_MM):
            raise ValueError(f"赛段距离须在 {MIN_SEGMENT_MM:.0f}..{MAX_SEGMENT_MM:.0f} mm：{distance_mm}")
        self.distance_mm = float(distance_mm)
        self.heading = heading if heading is not None else PrecisionLine()
        self.sync = sync if sync is not None else WheelSync()
        self.planner = planner if planner is not None else drive.WheelTrajectory()
        self.max_cross_mm = max_cross_mm
        self.max_yaw_deg = max_yaw_deg
        self.settle_timeout_s = settle_timeout_s
        self.arm_posture = arm_posture
        base_dyn = dynamics if dynamics is not None else ChassisDynamicsLimits()
        self.dynamics = (
            compute_arm_coupled_limits(arm_posture, base_dyn) if arm_posture is not None else base_dyn
        )

        peak_rpm = self._effective_peak_rpm()
        diag_scale = math.sqrt(0.5) if len(self.keys) == 2 else 1.0
        cruise_mm_s = max(60.0, peak_rpm * MM_PER_RPM_S * diag_scale)
        self.time_limit_s = min(MAX_SEGMENT_TIME_S, max(3.5, self.distance_mm / cruise_mm_s * 2.4 + 2.5))

        self.phase = "idle"  # idle | running | settling | done | fault | cancelled
        self.fault: str | None = None
        self.note = ""
        self.start_at: float | None = None
        self.release_at: float | None = None
        self.origin_counts: dict[str, int] | None = None
        self.tail = None
        self.tail_poses: deque = deque(maxlen=16)
        self.settled: dict | None = None
        self._cancelled = False
        self._last_out: dict[str, int] = ZERO.copy()
        self._last_step_at: float | None = None
        self.regen_braking_events: int = 0

    def _effective_peak_rpm(self) -> int:
        base_peak = request_rpm(self.keys)
        if self.arm_posture is None:
            return base_peak
        cap = (
            self.dynamics.max_translate_rpm
            if self.keys <= {"forward", "back"}
            else self.dynamics.max_strafe_rpm
        )
        return min(base_peak, cap)

    def _apply_regen_braking_guard(
        self, now: float, output: dict[str, int], motors: dict
    ) -> dict[str, int]:
        """Soften braking deceleration rate when live wheel VBUS climbs toward 28 V."""
        if self._last_step_at is None:
            self._last_step_at = now
            self._last_out = output.copy()
            return output
        dt = max(0.005, min(0.10, now - self._last_step_at))
        self._last_step_at = now

        v_samples = [
            m.bus_sample[1]
            for m in motors.values()
            if getattr(m, "bus_sample", None) is not None
        ]
        max_v_mv = max(v_samples) if v_samples else None
        scale = regen_braking_scale(
            max_v_mv,
            soft_v=self.dynamics.regen_soft_v,
            hard_v=self.dynamics.regen_hard_v,
        )
        if scale >= 0.999 and self.arm_posture is None:
            self._last_out = output.copy()
            return output

        max_drop = max(1, int(round(self.dynamics.decel_rpm_s * scale * dt)))
        guarded: dict[str, int] = {}
        clamped_any = False
        for w, target in output.items():
            prev = self._last_out.get(w, 0)
            # Only soften magnitude reductions (braking); never delay acceleration or sign reversal stops.
            if prev != 0 and abs(target) < abs(prev) and (target == 0 or prev * target > 0):
                drop = abs(prev) - abs(target)
                if drop > max_drop:
                    new_mag = max(0, abs(prev) - max_drop)
                    guarded[w] = int(math.copysign(new_mag, prev)) if new_mag else 0
                    clamped_any = True
                else:
                    guarded[w] = target
            else:
                guarded[w] = target
        if clamped_any and scale < 0.999:
            self.regen_braking_events += 1
        self._last_out = guarded.copy()
        return guarded

    def cancel(self, now: float, reason: str = "外部中止") -> tuple[dict[str, int], dict[str, int]]:
        self._cancelled = True
        self.note = reason
        if self.phase == "running":
            self.phase = "settling"
            self.release_at = now
            self.tail = None
            self.tail_poses.clear()
        elif self.phase == "idle":
            self.phase = "cancelled"
        return ZERO.copy(), ZERO.copy()

    def _fail(self, reason: str) -> tuple[dict[str, int], dict[str, int]]:
        self.phase = "fault"
        self.fault = reason
        self.note = reason
        return ZERO.copy(), ZERO.copy()

    def _coast(self, now: float, bridge) -> tuple[float, float, float]:
        sample = feedback(bridge, now)
        if not sample or sample[0] != self.heading.segment:
            raise ValueError("制动中定位失效")
        a = sample[1]
        s, e = project(self.heading.origin, self.heading.vector, a)
        max_hypot = max(930.0, self.distance_mm + 160.0)
        if (
            abs(angle(a[6] - self.heading.ref)) >= 3000
            or abs(e) >= 32.0
            or math.hypot(s, e) >= max_hypot
            or s < -3.0
        ):
            raise ValueError("制动超出赛段范围")
        before = self.tail or self.heading.previous
        step = (a[2] - before[2]) & 65535
        dt = (a[1] - before[1]) & 0xFFFFFFFF
        if (
            ((a[16] - before[16]) & 0xFFFFFFFF) != step
            or (not step and a[1:12] != before[1:12])
            or (
                step
                and (
                    not cadence(step, dt, True)
                    or math.dist(a[3:5], before[3:5]) * 0.01 > 1.5 + 0.43 * dt
                    or abs(angle(a[6] - before[6])) > 20 * dt
                )
            )
        ):
            raise ValueError("制动中定位跳变")
        self.tail = a
        if step:
            self.tail_poses.append(a)
            while len(self.tail_poses) > 3 and ((a[1] - self.tail_poses[1][1]) & 0xFFFFFFFF) >= 200:
                self.tail_poses.popleft()
        return s, e, angle(a[6] - self.heading.ref) * 0.001

    def _is_settled(self, now: float, motors: dict) -> bool:
        if len(self.tail_poses) < 3 or ((self.tail[1] - self.tail_poses[0][1]) & 0xFFFFFFFF) < 200:
            return False
        if any(
            math.dist(p[3:5], self.tail[3:5]) > 100 or abs(angle(p[6] - self.tail[6])) > 120
            for p in self.tail_poses
        ):
            return False
        if set(motors) != {1, 2, 3, 4}:
            return False
        for m in motors.values():
            a, b = m.position_pair
            if (
                not a
                or not b
                or a[0] <= self.release_at
                or not (0.05 <= b[0] - a[0] < 0.36)
                or not (0 <= now - b[0] < 0.36)
                or abs(a[1] - b[1]) > 48
            ):
                return False
        return True

    def step(
        self,
        now: float,
        cfg: drive.DriveConfig,
        bridge,
        motors: dict,
        stopped: bool,
    ) -> tuple[dict[str, int], dict[str, int]]:
        """Advance one control tick. Returns `(goal_rpm, output_rpm)`."""
        if self.phase in ("done", "fault", "cancelled"):
            return ZERO.copy(), ZERO.copy()

        if self.phase == "settling":
            try:
                s, e, yaw = self._coast(now, bridge)
            except ValueError as exc:
                return self._fail(str(exc))
            if not stopped or (now - self.release_at) < 0.5 or not self._is_settled(now, motors):
                if (now - self.release_at) >= self.settle_timeout_s:
                    return self._fail("制动后四轮或 OPS 未确认停稳")
                return ZERO.copy(), ZERO.copy()
            self.settled = {
                "direction": self.direction,
                "keys": name(self.keys),
                "target_mm": round(self.distance_mm, 3),
                "distance_stop": bool(self.heading.finished and not self._cancelled),
                "along_mm": round(s, 3),
                "along_error_mm": round(s - self.distance_mm, 3) if self.heading.finished else None,
                "cross_mm": round(e, 3),
                "yaw_deg": round(yaw, 3),
                "coast_sec": round(now - self.release_at, 3),
                "end_pose": self.tail,
            }
            self.phase = "cancelled" if self._cancelled else "done"
            self.note = "已中止并停稳" if self._cancelled else "到距停稳"
            self.heading.reset()
            self.sync.reset()
            self.planner.reset(now)
            return ZERO.copy(), ZERO.copy()

        if self.phase == "idle":
            if not stopped:
                return self._fail("起步前四轮未停稳")
            startup_err, _ = ops_guard.startup(bridge)
            if startup_err:
                return self._fail(startup_err)
            batch = WheelSync.coherent(motors, now)
            if not batch:
                return self._fail("起步缺少同步编码器")
            peak = request_rpm(self.keys)
            goal = drive.wheel_speeds(*drive.axes_from_actions(self.keys), peak, cfg)
            if not race_valid(cfg, self.keys, goal):
                return self._fail("赛速轮组配置不符")
            self.heading.reset()
            self.sync.reset()
            self.planner.reset(now)
            self._last_out = ZERO.copy()
            self._last_step_at = None
            self.origin_counts = {w: x for w, (_, x) in batch.items()}
            self.start_at = now
            self.phase = "running"
            self.note = "自主行进"

        if not (0 <= now - self.start_at < self.time_limit_s):
            return self._fail("自主赛段超时")

        peak = request_rpm(self.keys)
        eff_peak = self._effective_peak_rpm()
        goal = drive.wheel_speeds(*drive.axes_from_actions(self.keys), peak, cfg)
        planned = self.planner.update(goal, now)
        output = self.heading.translate(
            now,
            self.keys,
            cfg,
            goal,
            planned,
            bridge,
            motors,
            self.sync,
            stopped,
            distance=self.distance_mm,
        )
        if self.heading.reason or self.sync.fault:
            return self._fail(self.heading.reason or self.sync.fault)

        if self.arm_posture is not None:
            output = {
                w: max(-eff_peak, min(eff_peak, v))
                for w, v in output.items()
            }
        output = self._apply_regen_braking_guard(now, output, motors)

        if (
            abs(self.heading.cross_mm) >= self.max_cross_mm
            or abs(self.heading.error) >= self.max_yaw_deg
            or self.heading.along < -2.0
        ):
            return self._fail("偏线或航向超出赛段范围")
        if self.heading.velocity >= 385.0 or math.hypot(self.heading.along, self.heading.cross_mm) >= (
            self.distance_mm + 90.0
        ):
            return self._fail("地面速度或赛段行程异常")

        moved = max(abs(motors[drive.WHEEL_ID[w]].position - x) for w, x in self.origin_counts.items())
        max_counts = int((300000 if self.keys <= {"forward", "back"} else 525000) * max(1.0, self.distance_mm / 800.0))
        if moved >= max_counts:
            return self._fail("轮端行程达到保护上限")
        if moved >= 3300 and math.hypot(self.heading.along, self.heading.cross_mm) < 1.3:
            return self._fail("轮转与地面推进不符")

        if self.heading.finished:
            self.phase = "settling"
            self.release_at = now
            self.tail = None
            self.tail_poses.clear()
            self.note = "到距制动，等待停稳"
            return ZERO.copy(), ZERO.copy()

        bounded_peak = min(peak, self.heading.traction.bound(round(self.heading.limit)))
        if output.keys() != goal.keys() or any(
            type(v) is not int
            or abs(v) > bounded_peak
            or (
                v
                and goal[w] * v <= 0
                and not (len(self.keys) == 2 and not goal[w] and abs(v) <= 19 and self.heading.along >= 12)
            )
            for w, v in output.items()
        ):
            return self._fail("轮组方向或限幅异常")
        return goal, output


class PoseNavigator:
    """Multi-segment body-frame navigator with optional pre/post OPS yaw alignment."""

    def __init__(
        self,
        forward_mm: float,
        left_mm: float,
        *,
        prefer_cardinal: bool = True,
        replan_between_segments: bool = True,
        align_start_yaw_deg: float | None = None,
        target_yaw_deg: float | None = None,
        arm_posture: ArmPosture | None = None,
        dynamics: ChassisDynamicsLimits | None = None,
    ):
        self.target_forward_mm = float(forward_mm)
        self.target_left_mm = float(left_mm)
        self.prefer_cardinal = prefer_cardinal
        self.replan_between_segments = replan_between_segments
        self.align_start_yaw_deg = None if align_start_yaw_deg is None else float(align_start_yaw_deg)
        self.target_yaw_deg = None if target_yaw_deg is None else float(target_yaw_deg)
        self.arm_posture = arm_posture
        self.dynamics = dynamics

        self.phase = "idle"  # idle | pre_turn | running | post_turn | done | fault | cancelled
        self.fault: str | None = None
        self.start_origin: tuple[int, int] | None = None
        self.start_raw_yaw_mdeg: int | None = None
        self.queue: deque[PlannedSegment] = deque()
        self.residual_mm: tuple[float, float] = (0.0, 0.0)
        self.active: SegmentRunner | None = None
        self.turner: TurnRunner | None = None
        self.completed_segments: list[dict] = []
        self.completed_turns: list[dict] = []

    def _project_from_start(self, pose) -> tuple[float, float]:
        """Return (forward_mm, left_mm) of `pose` in the mission start body frame."""
        fwd_vec = world_vector(course({"forward"}), self.start_raw_yaw_mdeg)
        fwd_mm, left_mm = project(self.start_origin, fwd_vec, pose)
        return fwd_mm, left_mm

    def cancel(self, now: float, reason: str = "外部中止") -> tuple[dict[str, int], dict[str, int]]:
        self.queue.clear()
        if self.turner is not None:
            res = self.turner.cancel(now, reason)
            if self.turner.phase == "cancelled":
                self.phase = "cancelled"
            return res
        if self.active is not None:
            res = self.active.cancel(now, reason)
            if self.active.phase == "cancelled":
                self.phase = "cancelled"
            return res
        self.phase = "cancelled"
        return ZERO.copy(), ZERO.copy()

    def _load_plan(self, rem_forward_mm: float, rem_left_mm: float) -> None:
        segs, res = plan_body_segments(
            rem_forward_mm,
            rem_left_mm,
            prefer_cardinal=self.prefer_cardinal,
        )
        self.queue = deque(segs)
        self.residual_mm = res

    def _begin_translations(self, pose) -> None:
        self.start_origin = pose[3:5]
        self.start_raw_yaw_mdeg = pose[5]
        self._load_plan(self.target_forward_mm, self.target_left_mm)
        if self.queue:
            self.phase = "running"
        elif self.target_yaw_deg is not None:
            self.turner = TurnRunner(self.target_yaw_deg)
            self.phase = "post_turn"
        else:
            self.phase = "done"

    def step(
        self,
        now: float,
        cfg: drive.DriveConfig,
        bridge,
        motors: dict,
        stopped: bool,
    ) -> tuple[dict[str, int], dict[str, int]]:
        if self.phase in ("done", "fault", "cancelled"):
            return ZERO.copy(), ZERO.copy()

        if self.phase == "idle":
            startup_err, _ = ops_guard.startup(bridge)
            if startup_err:
                self.phase = "fault"
                self.fault = startup_err
                return ZERO.copy(), ZERO.copy()
            sample = feedback(bridge, now)
            if not sample:
                self.phase = "fault"
                self.fault = "起步缺少有效 OPS 位姿"
                return ZERO.copy(), ZERO.copy()
            if self.align_start_yaw_deg is not None:
                self.turner = TurnRunner(self.align_start_yaw_deg)
                self.phase = "pre_turn"
            else:
                self._begin_translations(sample[1])
                if self.phase == "done":
                    return ZERO.copy(), ZERO.copy()

        if self.phase in ("pre_turn", "post_turn"):
            goal, out = self.turner.step(now, cfg, bridge, motors, stopped)
            if self.turner.phase == "fault":
                self.phase = "fault"
                self.fault = self.turner.fault
                return ZERO.copy(), ZERO.copy()
            if self.turner.phase == "cancelled":
                if self.turner.settled:
                    self.completed_turns.append(self.turner.settled)
                self.phase = "cancelled"
                return ZERO.copy(), ZERO.copy()
            if self.turner.phase == "done":
                settled = self.turner.settled
                self.completed_turns.append(settled)
                self.turner = None
                if self.phase == "pre_turn":
                    self._begin_translations(settled["end_pose"])
                else:
                    self.phase = "done"
                return ZERO.copy(), ZERO.copy()
            return goal, out

        if self.active is None:
            if not self.queue:
                if self.target_yaw_deg is not None:
                    self.turner = TurnRunner(self.target_yaw_deg)
                    self.phase = "post_turn"
                else:
                    self.phase = "done"
                return ZERO.copy(), ZERO.copy()
            nxt = self.queue.popleft()
            self.active = SegmentRunner(
                nxt.direction,
                nxt.distance_mm,
                arm_posture=self.arm_posture,
                dynamics=self.dynamics,
            )

        goal, out = self.active.step(now, cfg, bridge, motors, stopped)

        if self.active.phase == "fault":
            self.phase = "fault"
            self.fault = self.active.fault
            return ZERO.copy(), ZERO.copy()

        if self.active.phase == "cancelled":
            if self.active.settled:
                self.completed_segments.append(self.active.settled)
            self.phase = "cancelled"
            return ZERO.copy(), ZERO.copy()

        if self.active.phase == "done":
            settled = self.active.settled
            self.completed_segments.append(settled)
            self.active = None
            if self.replan_between_segments and settled and settled.get("end_pose") is not None:
                done_f, done_l = self._project_from_start(settled["end_pose"])
                rem_f = self.target_forward_mm - done_f
                rem_l = self.target_left_mm - done_l
                self._load_plan(rem_f, rem_l)
            if not self.queue:
                if self.target_yaw_deg is not None:
                    self.turner = TurnRunner(self.target_yaw_deg)
                    self.phase = "post_turn"
                else:
                    self.phase = "done"
            return ZERO.copy(), ZERO.copy()

        return goal, out
