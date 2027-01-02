"""Closed-loop tests for pc_remote/multi_speed_navigator.py across all speed stages."""
from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
PC_REMOTE = ROOT / "pc_remote"
if str(PC_REMOTE) not in sys.path:
    sys.path.insert(0, str(PC_REMOTE))

import drive  # noqa: E402
from multi_speed_navigator import (  # noqa: E402
    MM_PER_RPM_S,
    MultiSpeedPoseNavigator,
    select_competition_stage,
)
from v59_kinematics import ArmPosture  # noqa: E402


class FakeMotor:
    def __init__(self) -> None:
        self.rpm = 0
        self.bus_sample = None


class Mecanum2DPlant:
    """2D Mecanum plant with configurable RF+LR diagonal lateral traction deficit."""

    def __init__(self, *, rf_lr_traction: float = 0.65, wheel_slew: float = 260.0) -> None:
        self.rf_lr_traction = rf_lr_traction
        self.wheel_slew = wheel_slew
        self.now = 10.0
        self.x_mm = 0.0
        self.y_wire_mm = 0.0  # +Y_wire = right, -Y_wire = left
        self.yaw_deg = 0.0
        self.wheel_rpm = {w: 0.0 for w in drive.WHEELS}
        self.cmd = {w: 0 for w in drive.WHEELS}
        self.motors = {i: FakeMotor() for i in (1, 2, 3, 4)}
        self.alive = True
        self.ops50 = False
        self.ops_v2 = False
        self.ops_sample = None
        self.publish()

    @property
    def stopped(self) -> bool:
        return all(abs(v) < 0.5 for v in self.wheel_rpm.values()) and all(
            v == 0 for v in self.cmd.values()
        )

    def publish(self) -> None:
        t_ms = int(round(self.now * 1000))
        yaw_mdeg = int(round(self.yaw_deg * 1000))
        row = (
            t_ms + 5,
            t_ms,
            (t_ms // 20) & 0xFFFF,
            int(round(self.x_mm * 100)),
            int(round(self.y_wire_mm * 100)),
            yaw_mdeg,
            yaw_mdeg,
            0,
            0,
            0,
            0,
            0,
            1,
            1,
            2,
            1,
            t_ms // 20,
            0,
            0,
            0,
            0,
            0,
        )
        self.ops_sample = (self.now, row)

    def advance(self, dt: float = 0.02) -> None:
        for w in drive.WHEELS:
            diff = self.cmd[w] - self.wheel_rpm[w]
            step = self.wheel_slew * dt
            if abs(diff) > step:
                self.wheel_rpm[w] += math.copysign(step, diff)
            else:
                self.wheel_rpm[w] = float(self.cmd[w])
        # Asymmetric diagonal traction: LF+RR = 1.0, RF+LR = rf_lr_traction
        lf = self.wheel_rpm["LF"] * MM_PER_RPM_S
        rr = self.wheel_rpm["RR"] * MM_PER_RPM_S
        rf = self.wheel_rpm["RF"] * MM_PER_RPM_S * self.rf_lr_traction
        lr = self.wheel_rpm["LR"] * MM_PER_RPM_S * self.rf_lr_traction

        vx_body = 0.25 * (lf + rf + lr + rr)
        vy_left = 0.25 * (-lf + rf + lr - rr)
        wz_deg_s = 0.25 * (-lf + rf - lr + rr) * 0.28  # effective chassis yaw rate

        rad = math.radians(self.yaw_deg)
        c, s = math.cos(rad), math.sin(rad)
        self.x_mm += (vx_body * c - vy_left * s) * dt
        self.y_wire_mm += (-vx_body * s - vy_left * c) * dt
        self.yaw_deg += wz_deg_s * dt
        self.now += dt
        self.publish()


class TestMultiSpeedNavigator(unittest.TestCase):
    def _run(self, fwd_mm: float, left_mm: float, *, stage: str = "AUTO", delta_yaw_deg: float = 0.0, rf_lr_traction: float = 0.65):
        cfg = drive.DriveConfig()
        plant = Mecanum2DPlant(rf_lr_traction=rf_lr_traction)
        nav = MultiSpeedPoseNavigator(fwd_mm, left_mm, delta_yaw_deg=delta_yaw_deg, stage=stage)
        for _ in range(650):
            plant.cmd = nav.step(plant.now, cfg, plant, plant.motors, plant.stopped)
            if nav.phase in ("done", "fault"):
                break
            plant.advance(0.02)
        self.assertEqual(nav.phase, "done", f"stage={stage} fault={nav.fault}")
        self.assertIsNotNone(nav.result)
        return nav.result

    def test_all_four_speed_stages_converge_under_35pct_lateral_asymmetry(self) -> None:
        cases = [
            ("FINE", 0.0, 25.0),        # 25 mm fine lateral ring alignment
            ("STATION", 0.0, 150.0),    # 150 mm inter-slot left strafe
            ("STATION", 0.0, -150.0),   # 150 mm inter-slot right strafe
            ("CRUISE", 0.0, 450.0),     # 450 mm medium left strafe
            ("RACE", 900.0, 0.0),       # 900 mm long forward transit
            ("RACE", 0.0, 750.0),       # 750 mm long lateral strafe
        ]
        for stage, fwd, left in cases:
            with self.subTest(stage=stage, fwd=fwd, left=left):
                res = self._run(fwd, left, stage=stage, rf_lr_traction=0.65)
                self.assertLessEqual(abs(res.err_forward_mm), 1.5, res)
                self.assertLessEqual(abs(res.err_left_mm), 1.5, res)
                self.assertLessEqual(abs(res.err_yaw_deg), 0.5, res)

    def test_auto_stage_selection_and_v59_arm_derating(self) -> None:
        self.assertEqual(select_competition_stage(20, 0).name, "FINE")
        self.assertEqual(select_competition_stage(0, 150).name, "STATION")
        self.assertEqual(select_competition_stage(500, 0).name, "CRUISE")
        self.assertEqual(select_competition_stage(1000, 0).name, "RACE")
        stowed = select_competition_stage(1000, 0, arm_posture=ArmPosture(0, 0, 0))
        extended = select_competition_stage(
            1000, 0, arm_posture=ArmPosture(180, 160, 90, carrying_payload=True)
        )
        self.assertLess(extended.max_axial_rpm, stowed.max_axial_rpm)
        self.assertLess(extended.max_lateral_rpm, stowed.max_lateral_rpm)


if __name__ == "__main__":
    unittest.main()
