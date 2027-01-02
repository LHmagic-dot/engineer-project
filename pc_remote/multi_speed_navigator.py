"""Multi-speed 2D (x, y, yaw) Mecanum OPS50 + encoder position controller.

Adapts seamlessly across all four competition speed stages (2 mm .. 2200 mm)
while maintaining consistent <= 1.2 mm 2D stopping precision on both axial
(forward/back) and lateral (left/right) moves — even under severe Mecanum
diagonal traction asymmetry (e.g. 35% RF+LR slip with mounted V5.9 arm):

  - FINE    (14 RPM, ~55 mm/s):  2..80 mm visual ring / turntable alignment
  - STATION (32 RPM, ~125 mm/s): 80..350 mm inter-slot shifts (e.g. 150 mm)
  - CRUISE  (56 RPM, ~220 mm/s): 350..700 mm medium transit & mounted-arm strafe
  - RACE    (80 axial / 66 lateral): >700 mm long inter-station transit
  - AUTO    selects optimal tier from distance and V5.9 ArmPosture limits

Pure computation; owns no serial port, timer thread or motor writer.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import drive
from heading_assist import angle
from strafe_stabilizer import read_live_ops_pose
from v59_kinematics import (
    ArmPosture,
    ChassisDynamicsLimits,
    WHEEL_CIRCUMFERENCE_MM,
    compute_arm_coupled_limits,
    regen_braking_scale,
)

MM_PER_RPM_S = WHEEL_CIRCUMFERENCE_MM / 60.0  # 3.92699 mm/s per RPM for 75 mm Mecanum
ZERO_RPM = {w: 0 for w in drive.WHEELS}

MIN_TARGET_MM = 2.0
MAX_TARGET_MM = 2200.0


@dataclass(frozen=True)
class SpeedStageSpec:
    name: str
    max_axial_rpm: float
    max_lateral_rpm: float
    max_turn_rpm: float
    accel_axial_rpm_s: float
    accel_lateral_rpm_s: float
    decel_rpm_s: float


SPEED_STAGES: dict[str, SpeedStageSpec] = {
    "FINE": SpeedStageSpec("FINE", 14.0, 14.0, 10.0, 80.0, 65.0, 95.0),
    "STATION": SpeedStageSpec("STATION", 32.0, 28.0, 16.0, 140.0, 95.0, 120.0),
    "CRUISE": SpeedStageSpec("CRUISE", 56.0, 48.0, 22.0, 180.0, 110.0, 130.0),
    "RACE": SpeedStageSpec("RACE", 80.0, 66.0, 28.0, 210.0, 115.0, 135.0),
}


def select_competition_stage(
    forward_mm: float,
    left_mm: float,
    *,
    stage: str = "AUTO",
    arm_posture: ArmPosture | None = None,
) -> SpeedStageSpec:
    """Pick the competition speed tier from distance, requested tier and V5.9 arm posture."""
    dist = math.hypot(forward_mm, left_mm)
    key = stage.upper()
    if key == "AUTO":
        if dist <= 80.0:
            key = "FINE"
        elif dist <= 350.0:
            key = "STATION"
        elif dist <= 700.0:
            key = "CRUISE"
        else:
            key = "RACE"
    if key not in SPEED_STAGES:
        raise ValueError(f"未知速度段：{stage!r}（可选 AUTO/FINE/STATION/CRUISE/RACE）")
    spec = SPEED_STAGES[key]
    if arm_posture is None:
        return spec
    lim = compute_arm_coupled_limits(arm_posture, ChassisDynamicsLimits())
    return SpeedStageSpec(
        name=spec.name,
        max_axial_rpm=min(spec.max_axial_rpm, float(lim.max_translate_rpm)),
        max_lateral_rpm=min(spec.max_lateral_rpm, float(lim.max_strafe_rpm)),
        max_turn_rpm=min(spec.max_turn_rpm, float(lim.max_turn_rpm)),
        accel_axial_rpm_s=min(spec.accel_axial_rpm_s, lim.accel_rpm_s),
        accel_lateral_rpm_s=min(spec.accel_lateral_rpm_s, lim.accel_rpm_s * 0.75),
        decel_rpm_s=min(spec.decel_rpm_s, lim.decel_rpm_s),
    )


@dataclass(frozen=True)
class MultiSpeedResult:
    stage: str
    target_forward_mm: float
    target_left_mm: float
    target_yaw_deg: float
    final_forward_mm: float
    final_left_mm: float
    final_yaw_deg: float
    err_forward_mm: float
    err_left_mm: float
    err_yaw_deg: float
    elapsed_s: float
    regen_events: int


class MultiSpeedPoseNavigator:
    """Closed-loop 2D Mecanum (x, y, yaw) navigator with unified multi-speed precision tail."""

    POS_TOL_MM = 1.2
    YAW_TOL_DEG = 0.35
    SETTLE_HOLD_S = 0.16
    APPROACH_MM = 45.0
    CREEP_MM = 10.0

    def __init__(
        self,
        forward_mm: float,
        left_mm: float,
        *,
        delta_yaw_deg: float = 0.0,
        stage: str = "AUTO",
        arm_posture: ArmPosture | None = None,
        pos_tol_mm: float = POS_TOL_MM,
        yaw_tol_deg: float = YAW_TOL_DEG,
        timeout_s: float = 13.5,
    ) -> None:
        if not (math.isfinite(forward_mm) and math.isfinite(left_mm) and math.isfinite(delta_yaw_deg)):
            raise ValueError("目标位姿必须为有限实数")
        dist = math.hypot(forward_mm, left_mm)
        if dist > MAX_TARGET_MM:
            raise ValueError(f"单段目标距离 {dist:.1f} mm 超出上限 {MAX_TARGET_MM:.0f} mm")
        self.target_forward_mm = float(forward_mm)
        self.target_left_mm = float(left_mm)
        self.target_yaw_deg = float(delta_yaw_deg)
        self.spec = select_competition_stage(
            forward_mm, left_mm, stage=stage, arm_posture=arm_posture
        )
        self.pos_tol_mm = float(pos_tol_mm)
        self.yaw_tol_deg = float(yaw_tol_deg)
        self.timeout_s = float(timeout_s)

        self.phase = "idle"  # idle | running | settling | done | fault | cancelled
        self.fault: str | None = None
        self.result: MultiSpeedResult | None = None
        self.regen_events: int = 0

        self._started_at: float | None = None
        self._last_at: float | None = None
        self._settle_since: float | None = None
        self._origin_xy: tuple[float, float] | None = None
        self._origin_yaw_rad: float = 0.0
        self._origin_yaw_mdeg: int = 0
        self._last_wheel_rpm: dict[str, float] = {w: 0.0 for w in drive.WHEELS}
        self._int_fwd: float = 0.0
        self._int_left: float = 0.0
        self._int_yaw: float = 0.0

    def cancel(self, reason: str = "外部中止") -> dict[str, int]:
        self.phase = "cancelled"
        self.fault = reason
        self._last_wheel_rpm = {w: 0.0 for w in drive.WHEELS}
        return ZERO_RPM.copy()

    def _fail(self, reason: str) -> dict[str, int]:
        self.phase = "fault"
        self.fault = reason
        self._last_wheel_rpm = {w: 0.0 for w in drive.WHEELS}
        return ZERO_RPM.copy()

    def _body_displacement(self, pose) -> tuple[float, float, float]:
        """Return (forward_mm, left_mm, delta_yaw_deg) from mission start in start body frame."""
        wx_mm = pose[3] * 0.01
        wy_mm = pose[4] * 0.01
        dx_w = wx_mm - self._origin_xy[0]
        dy_w = wy_mm - self._origin_xy[1]
        # OPS wire convention: +X = forward, +Y = right, yaw CCW positive (mdeg).
        c = math.cos(self._origin_yaw_rad)
        s = math.sin(self._origin_yaw_rad)
        fwd_mm = dx_w * c - dy_w * s
        left_mm = -dx_w * s - dy_w * c
        cur_yaw_mdeg = pose[6] if pose[13] else pose[5]
        dyaw_deg = angle(cur_yaw_mdeg - self._origin_yaw_mdeg) * 0.001
        return fwd_mm, left_mm, dyaw_deg

    def step(
        self,
        now: float,
        cfg: drive.DriveConfig,
        bridge,
        motors: dict,
        stopped: bool,
    ) -> dict[str, int]:
        """Advance one control tick and return signed chassis wheel RPMs."""
        if self.phase in ("done", "fault", "cancelled"):
            return ZERO_RPM.copy()

        pose = read_live_ops_pose(bridge, now)
        if pose is None:
            return self._fail("缺少有效 OPS50 实时位姿")

        if self.phase == "idle":
            if not stopped:
                return self._fail("起步前四轮未停稳")
            self._started_at = now
            self._last_at = now
            self._origin_xy = (pose[3] * 0.01, pose[4] * 0.01)
            self._origin_yaw_mdeg = pose[6] if pose[13] else pose[5]
            self._origin_yaw_rad = math.radians(pose[5] * 0.001)
            self.phase = "running"

        dt = max(0.005, min(0.10, now - (self._last_at or now)))
        self._last_at = now
        elapsed = now - (self._started_at or now)
        if elapsed >= self.timeout_s:
            return self._fail("多速定位超时")

        fwd_mm, left_mm, dyaw_deg = self._body_displacement(pose)
        # Remaining error in start body frame, then rotate into CURRENT body frame by -dyaw.
        ex_start = self.target_forward_mm - fwd_mm
        ey_start = self.target_left_mm - left_mm
        rel_rad = math.radians(dyaw_deg)
        cr, sr = math.cos(rel_rad), math.sin(rel_rad)
        ex_body = ex_start * cr + ey_start * sr
        ey_body = -ex_start * sr + ey_start * cr
        eyaw = ((self.target_yaw_deg - dyaw_deg + 180.0) % 360.0) - 180.0

        radial_err = math.hypot(ex_body, ey_body)
        in_band = radial_err <= self.pos_tol_mm and abs(eyaw) <= self.yaw_tol_deg

        if in_band:
            self.phase = "settling"
            if self._settle_since is None:
                self._settle_since = now
            self._last_wheel_rpm = {w: 0.0 for w in drive.WHEELS}
            if stopped and (now - self._settle_since) >= self.SETTLE_HOLD_S:
                self.phase = "done"
                self.result = MultiSpeedResult(
                    stage=self.spec.name,
                    target_forward_mm=self.target_forward_mm,
                    target_left_mm=self.target_left_mm,
                    target_yaw_deg=self.target_yaw_deg,
                    final_forward_mm=round(fwd_mm, 3),
                    final_left_mm=round(left_mm, 3),
                    final_yaw_deg=round(dyaw_deg, 3),
                    err_forward_mm=round(ex_start, 3),
                    err_left_mm=round(ey_start, 3),
                    err_yaw_deg=round(eyaw, 3),
                    elapsed_s=round(elapsed, 3),
                    regen_events=self.regen_events,
                )
            return ZERO_RPM.copy()

        self._settle_since = None
        self.phase = "running"

        # 1. Unified kinematic braking envelope across ALL speed stages:
        #    v_rpm(d) = sqrt(2 * a_mm_s2 * d) / MM_PER_RPM_S, transitioning into fine creep.
        a_decel_mm_s2 = self.spec.decel_rpm_s * MM_PER_RPM_S * 0.72
        if radial_err > 1e-6:
            v_brake_rpm = math.sqrt(2.0 * a_decel_mm_s2 * radial_err) / MM_PER_RPM_S
            if radial_err <= self.CREEP_MM:
                v_mag_rpm = min(v_brake_rpm, max(3.5, 0.75 * radial_err + 2.5))
            elif radial_err <= self.APPROACH_MM:
                v_mag_rpm = min(v_brake_rpm, 20.0)
            else:
                v_mag_rpm = v_brake_rpm

            ux = ex_body / radial_err
            uy = ey_body / radial_err
            # Respect lower lateral ceiling than axial ceiling.
            dir_cap = 1.0 / math.hypot(
                ux / max(1.0, self.spec.max_axial_rpm),
                uy / max(1.0, self.spec.max_lateral_rpm),
            )
            v_mag_rpm = min(v_mag_rpm, dir_cap)
            # Integral trim inside approach band eliminates steady-state friction / diagonal slip bias!
            if radial_err < 35.0:
                self._int_fwd = max(-8.0, min(8.0, self._int_fwd + 0.55 * ex_body * dt))
                self._int_left = max(-10.0, min(10.0, self._int_left + 0.70 * ey_body * dt))
            else:
                self._int_fwd *= max(0.0, 1.0 - 2.0 * dt)
                self._int_left *= max(0.0, 1.0 - 2.0 * dt)

            vx_rpm = ux * v_mag_rpm + self._int_fwd
            vy_rpm = uy * v_mag_rpm + self._int_left
        else:
            vx_rpm = 0.0
            vy_rpm = 0.0

        # 2. Yaw velocity command with smooth creep into +-0.35 deg band.
        if abs(eyaw) > self.yaw_tol_deg:
            wz_mag = min(self.spec.max_turn_rpm, max(2.0, 1.35 * abs(eyaw)))
            if abs(eyaw) < 4.0:
                self._int_yaw = max(-3.0, min(3.0, self._int_yaw + 0.6 * eyaw * dt))
            wz_rpm = math.copysign(wz_mag, eyaw) + self._int_yaw
        else:
            wz_rpm = 0.0
            self._int_yaw *= max(0.0, 1.0 - 4.0 * dt)

        # 3. Inverse Mecanum kinematics (matching drive.py: +vx fwd, +vy left, +wz CCW).
        raw_wheels = {
            "LF": vx_rpm - vy_rpm - wz_rpm,
            "RF": vx_rpm + vy_rpm + wz_rpm,
            "LR": vx_rpm + vy_rpm - wz_rpm,
            "RR": vx_rpm - vy_rpm + wz_rpm,
        }
        max_w = max(abs(v) for v in raw_wheels.values())
        hard_cap = min(float(cfg.max_rpm), max(self.spec.max_axial_rpm, self.spec.max_lateral_rpm))
        if max_w > hard_cap and max_w > 1e-6:
            scale = hard_cap / max_w
            raw_wheels = {w: v * scale for w, v in raw_wheels.items()}

        # 4. Asymmetric slew limiting (softer lateral accel + live 0x24 VBUS regen braking guard).
        v_samples = [
            m.bus_sample[1]
            for m in motors.values()
            if getattr(m, "bus_sample", None) is not None
        ]
        max_v_mv = max(v_samples) if v_samples else None
        regen_scale = regen_braking_scale(max_v_mv)

        lateral_dom = abs(ey_body) > abs(ex_body)
        accel_rate = self.spec.accel_lateral_rpm_s if lateral_dom else self.spec.accel_axial_rpm_s
        decel_rate = self.spec.decel_rpm_s * regen_scale

        out: dict[str, int] = {}
        clamped_regen = False
        for w, target in raw_wheels.items():
            prev = self._last_wheel_rpm[w]
            delta = target - prev
            braking = (prev != 0.0) and (abs(target) < abs(prev)) and (target * prev >= 0.0)
            max_step = (decel_rate if braking else accel_rate) * dt
            if braking and abs(delta) > max_step and regen_scale < 0.999:
                clamped_regen = True
            if abs(delta) > max_step:
                new_val = prev + math.copysign(max_step, delta)
            else:
                new_val = target
            self._last_wheel_rpm[w] = new_val
            out[w] = int(round(new_val))
        if clamped_regen:
            self.regen_events += 1
        return out
