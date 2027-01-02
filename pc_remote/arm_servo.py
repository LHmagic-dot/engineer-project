"""Closed-loop multi-speed 3-axis position servo for V5.9 mechanical arm.

Controls all three CAN2 arm axes simultaneously using live UT/UO feedback and
produces bounded UV effort vectors `(yaw_effort, lift_effort, extend_effort)`
matched to the `RC_COMPETITION_ARM=1` STM32 firmware (`ymax=15000`,
`lift=240 RPM`, `extend=80 RPM`):
  - Yaw    (DM-J4310):  effort 10000 = 1.0 rad/s (max 14000 = 1.40 rad/s = 80.2 deg/s)
  - Lift   (ID5 X35):   effort  1000 = 240.0 RPM (~32 mm/s on M8 leadscrew)
  - Extend (ID6 X28):   effort  1000 =  80.0 RPM (~80 mm/s on rack & pinion)

Each axis uses a continuous kinematic braking law `v(e) = sqrt(2 * a * |e|)`
into a fine proportional creep zone and 2-sample stationary settle verification,
giving uniform sub-millimeter precision across FINE, LINKED and COMPETITION
speed tiers with zero overshoot and software stroke soft-limits.
"""
from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ArmSpeedTier:
    name: str
    yaw_max_effort: int     # 0.0001 rad/s per unit (max 14000)
    lift_max_effort: int    # 0..1000 (1000 = 240 RPM)
    extend_max_effort: int  # 0..1000 (1000 = 80 RPM)


ARM_SPEED_TIERS: dict[str, ArmSpeedTier] = {
    "FINE": ArmSpeedTier("FINE", 3000, 200, 200),
    "LINKED": ArmSpeedTier("LINKED", 8500, 600, 600),
    "COMPETITION": ArmSpeedTier("COMPETITION", 14000, 1000, 1000),
}


@dataclass(frozen=True)
class ArmSoftLimits:
    yaw_min_mrad: int = -3142
    yaw_max_mrad: int = 3142
    lift_min_counts: int = -90000
    lift_max_counts: int = 90000
    extend_min_counts: int = -12000
    extend_max_counts: int = 12000


@dataclass(frozen=True)
class ArmPoseState:
    yaw_mrad: int           # DM-J4310 position in mrad (UT `yp`)
    lift_counts: int        # ID5 signed 0.1 deg counts (UT `pm0`/`pn0`)
    extend_counts: int      # ID6 signed 0.1 deg counts (UT `pm1`/`pn1`)
    yaw_vel_mrad_s: int = 0
    lift_rpm10: int = 0
    extend_rpm10: int = 0


def _axis_velocity_effort(
    error: float,
    *,
    tol: float,
    creep_band: float,
    max_effort: int,
    min_effort: int,
    decel_units_s2: float,
    units_per_effort_s: float,
) -> int:
    """Compute signed effort via `sqrt(2*a*|e|)` braking envelope + fine creep."""
    mag = abs(error)
    if mag <= tol:
        return 0
    # Kinematic stopping speed in physical units/s -> effort units
    v_brake_u_s = math.sqrt(2.0 * decel_units_s2 * mag)
    eff = v_brake_u_s / units_per_effort_s
    if mag <= creep_band:
        # Proportional taper inside creep band prevents limit-cycle chatter.
        creep_eff = min_effort + (eff - min_effort) * (mag / creep_band)
        eff = min(eff, max(float(min_effort), creep_eff))
    eff = max(float(min_effort), min(float(max_effort), eff))
    return int(round(math.copysign(eff, error)))


class ThreeAxisPositionServo:
    """Multi-speed closed-loop 3-axis position controller outputting STM32 UV efforts."""

    # Physical unit conversion for RC_COMPETITION_ARM=1:
    #   Yaw:    1 effort = 0.0001 rad/s = 0.1 mrad/s
    #   Lift:   1000 effort = 240 RPM = 14400 (0.1 deg counts)/s -> 14.4 counts/s per effort
    #   Extend: 1000 effort =  80 RPM =  4800 (0.1 deg counts)/s ->  4.8 counts/s per effort
    YAW_MRAD_S_PER_EFFORT = 0.1
    LIFT_COUNTS_S_PER_EFFORT = 14.4
    EXTEND_COUNTS_S_PER_EFFORT = 4.8

    YAW_TOL_MRAD = 3       # +-0.17 deg
    LIFT_TOL_COUNTS = 90   # +-0.20 mm on 8 mm/rev leadscrew
    EXTEND_TOL_COUNTS = 15 # +-0.25 mm on 60 mm/rev rack-and-pinion

    def __init__(
        self,
        target_yaw_mrad: int,
        target_lift_counts: int,
        target_extend_counts: int,
        *,
        tier: str = "COMPETITION",
        soft_limits: ArmSoftLimits | None = None,
        timeout_s: float = 8.0,
    ) -> None:
        key = tier.upper()
        if key not in ARM_SPEED_TIERS:
            raise ValueError(f"未知机械臂速度档：{tier!r}")
        self.tier = ARM_SPEED_TIERS[key]
        self.limits = soft_limits or ArmSoftLimits()
        if not (self.limits.yaw_min_mrad <= target_yaw_mrad <= self.limits.yaw_max_mrad):
            raise ValueError(f"回转目标 {target_yaw_mrad} mrad 超出软限位")
        if not (self.limits.lift_min_counts <= target_lift_counts <= self.limits.lift_max_counts):
            raise ValueError(f"升降目标 {target_lift_counts} counts 超出软限位")
        if not (self.limits.extend_min_counts <= target_extend_counts <= self.limits.extend_max_counts):
            raise ValueError(f"伸缩目标 {target_extend_counts} counts 超出软限位")

        self.target = (int(target_yaw_mrad), int(target_lift_counts), int(target_extend_counts))
        self.timeout_s = float(timeout_s)
        self.phase = "idle"  # idle | running | done | fault
        self.fault: str | None = None
        self._started_at: float | None = None
        self._settle_ticks: int = 0

    def step(self, now: float, state: ArmPoseState) -> tuple[int, int, int]:
        """Compute bounded `(yaw_effort, lift_effort, extend_effort)` for STM32 `UV`."""
        if self.phase in ("done", "fault"):
            return (0, 0, 0)
        if self._started_at is None:
            self._started_at = now
            self.phase = "running"
        if (now - self._started_at) >= self.timeout_s:
            self.phase = "fault"
            self.fault = "三轴定位超时"
            return (0, 0, 0)

        # Software stroke soft-limit guard on live measured state.
        if (
            not (self.limits.yaw_min_mrad - 50 <= state.yaw_mrad <= self.limits.yaw_max_mrad + 50)
            or not (self.limits.lift_min_counts - 500 <= state.lift_counts <= self.limits.lift_max_counts + 500)
            or not (self.limits.extend_min_counts - 300 <= state.extend_counts <= self.limits.extend_max_counts + 300)
        ):
            self.phase = "fault"
            self.fault = "三轴触发软件行程软限位"
            return (0, 0, 0)

        e_yaw = self.target[0] - state.yaw_mrad
        e_lift = self.target[1] - state.lift_counts
        e_ext = self.target[2] - state.extend_counts

        yaw_eff = _axis_velocity_effort(
            float(e_yaw),
            tol=float(self.YAW_TOL_MRAD),
            creep_band=40.0,
            max_effort=self.tier.yaw_max_effort,
            min_effort=180,
            decel_units_s2=1600.0,
            units_per_effort_s=self.YAW_MRAD_S_PER_EFFORT,
        )
        lift_eff = _axis_velocity_effort(
            float(e_lift),
            tol=float(self.LIFT_TOL_COUNTS),
            creep_band=1200.0,
            max_effort=self.tier.lift_max_effort,
            min_effort=20,
            decel_units_s2=18000.0,
            units_per_effort_s=self.LIFT_COUNTS_S_PER_EFFORT,
        )
        ext_eff = _axis_velocity_effort(
            float(e_ext),
            tol=float(self.EXTEND_TOL_COUNTS),
            creep_band=300.0,
            max_effort=self.tier.extend_max_effort,
            min_effort=20,
            decel_units_s2=8000.0,
            units_per_effort_s=self.EXTEND_COUNTS_S_PER_EFFORT,
        )

        # Quantize stepper efforts to multiples of 10 matching mechanism_parallel.c.
        if lift_eff:
            lift_eff = int(math.copysign(max(20, 10 * round(abs(lift_eff) / 10.0)), lift_eff))
        if ext_eff:
            ext_eff = int(math.copysign(max(20, 10 * round(abs(ext_eff) / 10.0)), ext_eff))

        still = (
            abs(state.yaw_vel_mrad_s) <= 15
            and abs(state.lift_rpm10) <= 10
            and abs(state.extend_rpm10) <= 10
        )
        if yaw_eff == 0 and lift_eff == 0 and ext_eff == 0:
            if still:
                self._settle_ticks += 1
                if self._settle_ticks >= 2:
                    self.phase = "done"
            else:
                self._settle_ticks = 0
            return (0, 0, 0)

        self._settle_ticks = 0
        return (yaw_eff, lift_eff, ext_eff)
