"""V5.9 robot CAD geometry, 3-slot turntable indexer & arm-chassis coupled dynamics.

Geometric constants extracted directly from SolidWorks V5.9 assembly & STEP files
(`V5.9.zip`):
  - Chassis drive: 4x 75 mm Mecanum wheels (235.619 mm/rev), 65536 counts/rev X42S
  - Locator module: 48 mm omniwheels on MGN9C linear rail suspension
  - 2nd-floor carbon deck: 260.0 x 245.0 mm, yaw clearance bore R = 42.5 mm (D = 85 mm)
  - 3-axis arm:
      * Yaw (DM-J4310) on 1st-floor CNC adapter plate
      * Lift (ID5 X35): M8 x 240 mm leadscrew + MGN7C-230 mm / MGN9C-200 mm guides
      * Extension (ID6 X28): center rack-and-pinion double rail (204 mm CNC beams,
        200 mm MGN9C rails) with fixed vision bridge (112 mm PLA support)
      * Gripper: vertical dual-finger linkage with 25T-35.5 mm servo horn
  - 3-slot onboard turntable: cup pocket R = 32.0 mm, cup ring ID = 56.0 mm / OD = 62.0 mm

Pure offline computation; owns no serial port, timer or hardware state.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

# Verified V5.9 CAD dimensions (mm)
WHEEL_DIAMETER_MM = 75.0
WHEEL_CIRCUMFERENCE_MM = math.pi * WHEEL_DIAMETER_MM
COUNTS_PER_REV = 65536
MM_PER_COUNT = WHEEL_CIRCUMFERENCE_MM / COUNTS_PER_REV

LOCATOR_OMNI_DIAMETER_MM = 48.0
DECK_LENGTH_MM = 260.0
DECK_WIDTH_MM = 245.0
YAW_BORE_DIAMETER_MM = 85.0

LIFT_LEADSCREW_DIAMETER_MM = 8.0
LIFT_SCREW_LENGTH_MM = 240.0
LIFT_RAIL_LENGTH_MM = 230.0
EXTEND_BEAM_LENGTH_MM = 204.0
EXTEND_RAIL_LENGTH_MM = 200.0
VISION_BRIDGE_SPAN_MM = 112.0

TURNTABLE_POCKET_DIAMETER_MM = 64.0
TURNTABLE_CUP_ID_MM = 56.0
TURNTABLE_CUP_OD_MM = 62.0
TURNTABLE_CUP_HEIGHT_MM = 13.0
TURNTABLE_SLOTS = 3
TURNTABLE_SLOT_STEP_DEG = 120.0


@dataclass(frozen=True)
class ArmPosture:
    """Instantaneous V5.9 3-axis arm posture for CG/inertia-aware chassis limits."""

    lift_mm: float = 0.0        # Height above retracted bottom (0..~210 mm)
    extend_mm: float = 0.0      # Forward rail extension (0..~180 mm)
    yaw_deg: float = 0.0        # Yaw angle from stowed center (-180..180 deg)
    carrying_payload: bool = False


@dataclass(frozen=True)
class ChassisDynamicsLimits:
    """Bounded chassis velocity & asymmetric accel/decel limits for OPS navigation."""

    max_translate_rpm: int = 80
    max_strafe_rpm: int = 72
    max_turn_rpm: int = 28
    accel_rpm_s: float = 220.0
    decel_rpm_s: float = 135.0  # Gentler braking slew to suppress ID2 regen voltage spikes
    regen_soft_v: float = 25.5
    regen_hard_v: float = 27.2


def compute_arm_coupled_limits(
    posture: ArmPosture,
    base: ChassisDynamicsLimits | None = None,
) -> ChassisDynamicsLimits:
    """Derate chassis speed and accel/decel smoothly as arm CG rises or extends.

    When the V5.9 mechanical arm is stowed (lift_mm <= 20, extend_mm <= 15, no payload),
    full competition speed is preserved. Extending the 200 mm double-rail carriage or
    raising the M8 leadscrew lift increases pitch/roll overturning moment and wheel load
    asymmetry on the rigid Mecanum frame, so speed and braking slew are smoothly scaled
    down to prevent slip and regenerative voltage spikes.
    """
    ref = base or ChassisDynamicsLimits()
    if not (
        math.isfinite(posture.lift_mm)
        and math.isfinite(posture.extend_mm)
        and math.isfinite(posture.yaw_deg)
    ):
        raise ValueError("机械臂姿态参数必须为有限实数")

    lift_norm = min(1.0, max(0.0, (posture.lift_mm - 20.0) / 180.0))
    ext_norm = min(1.0, max(0.0, (posture.extend_mm - 15.0) / 165.0))
    lateral_factor = 1.0 + 0.15 * abs(math.sin(math.radians(posture.yaw_deg)))
    payload_penalty = 0.10 if posture.carrying_payload else 0.0

    # Combined risk index in [0.0, 1.0]
    risk = min(1.0, (0.35 * lift_norm + 0.55 * ext_norm) * lateral_factor + payload_penalty)

    speed_scale = max(0.45, 1.0 - 0.50 * risk)
    accel_scale = max(0.40, 1.0 - 0.55 * risk)
    decel_scale = max(0.45, 1.0 - 0.50 * risk)

    return ChassisDynamicsLimits(
        max_translate_rpm=max(20, int(round(ref.max_translate_rpm * speed_scale))),
        max_strafe_rpm=max(18, int(round(ref.max_strafe_rpm * speed_scale))),
        max_turn_rpm=max(12, int(round(ref.max_turn_rpm * speed_scale))),
        accel_rpm_s=round(max(60.0, ref.accel_rpm_s * accel_scale), 2),
        decel_rpm_s=round(max(50.0, ref.decel_rpm_s * decel_scale), 2),
        regen_soft_v=ref.regen_soft_v,
        regen_hard_v=ref.regen_hard_v,
    )


def regen_braking_scale(
    max_wheel_v_mv: int | float | None,
    *,
    soft_v: float = 25.5,
    hard_v: float = 27.2,
    min_scale: float = 0.25,
) -> float:
    """Compute braking deceleration scale in [min_scale, 1.0] from live wheel VBUS (mV).

    Below `soft_v` (25.5 V), full braking deceleration is allowed (`1.0`).
    As live VBUS rises toward `hard_v` (27.2 V, safely below the 28.0 V trip),
    deceleration slew is linearly softened down to `min_scale` to absorb kinetic
    energy smoothly without triggering X42S overvoltage protection.
    """
    if max_wheel_v_mv is None:
        return 1.0
    if not math.isfinite(max_wheel_v_mv):
        raise ValueError("母线电压必须为有限实数")
    volts = float(max_wheel_v_mv) * 0.001
    if volts <= soft_v:
        return 1.0
    if volts >= hard_v:
        return min_scale
    frac = (volts - soft_v) / (hard_v - soft_v)
    return 1.0 - frac * (1.0 - min_scale)


class TurntableIndexer:
    """3-slot V5.9 onboard material turntable servo angle mapper (120 deg spacing)."""

    def __init__(self, *, zero_deg: float = 0.0, direction: int = 1) -> None:
        if direction not in (-1, 1):
            raise ValueError("转盘方向必须为 +1 或 -1")
        if not math.isfinite(zero_deg):
            raise ValueError("转盘零点角度必须为有限实数")
        self.zero_deg = float(zero_deg)
        self.direction = int(direction)

    def slot_angle_deg(self, slot: int) -> float:
        """Return target servo angle in [0, 360) for carrier slot 1, 2 or 3."""
        if slot not in (1, 2, 3):
            raise ValueError(f"物料转盘工位必须为 1/2/3：{slot}")
        raw = self.zero_deg + self.direction * (slot - 1) * TURNTABLE_SLOT_STEP_DEG
        return raw % 360.0

    def shortest_delta_deg(self, from_slot: int, to_slot: int) -> float:
        """Return signed shortest rotation (-180, +180] deg between two carrier slots."""
        a0 = self.slot_angle_deg(from_slot)
        a1 = self.slot_angle_deg(to_slot)
        delta = (a1 - a0 + 180.0) % 360.0 - 180.0
        return 180.0 if delta == -180.0 else delta
