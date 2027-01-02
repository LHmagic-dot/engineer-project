"""Offline unit tests for pc_remote/v59_kinematics.py."""
from __future__ import annotations

from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
PC_REMOTE = ROOT / "pc_remote"
if str(PC_REMOTE) not in sys.path:
    sys.path.insert(0, str(PC_REMOTE))

from v59_kinematics import (  # noqa: E402
    ArmPosture,
    ChassisDynamicsLimits,
    TurntableIndexer,
    WHEEL_CIRCUMFERENCE_MM,
    WHEEL_DIAMETER_MM,
    compute_arm_coupled_limits,
    regen_braking_scale,
)


class V59KinematicsTests(unittest.TestCase):
    def test_wheel_geometry_constants(self) -> None:
        self.assertEqual(WHEEL_DIAMETER_MM, 75.0)
        self.assertAlmostEqual(WHEEL_CIRCUMFERENCE_MM, 235.619449, places=4)

    def test_stowed_arm_preserves_full_limits(self) -> None:
        base = ChassisDynamicsLimits()
        stowed = ArmPosture(lift_mm=10.0, extend_mm=5.0, yaw_deg=0.0, carrying_payload=False)
        lim = compute_arm_coupled_limits(stowed, base)
        self.assertEqual(lim, base)

    def test_extended_high_arm_derates_speed_and_braking(self) -> None:
        base = ChassisDynamicsLimits()
        extended = ArmPosture(lift_mm=190.0, extend_mm=170.0, yaw_deg=90.0, carrying_payload=True)
        lim = compute_arm_coupled_limits(extended, base)
        self.assertLess(lim.max_translate_rpm, base.max_translate_rpm)
        self.assertLess(lim.max_strafe_rpm, base.max_strafe_rpm)
        self.assertLess(lim.accel_rpm_s, base.accel_rpm_s)
        self.assertLess(lim.decel_rpm_s, base.decel_rpm_s)
        self.assertGreaterEqual(lim.max_translate_rpm, 20)
        self.assertGreaterEqual(lim.decel_rpm_s, 50.0)

    def test_regen_braking_scale_monotonic_and_clamped(self) -> None:
        self.assertEqual(regen_braking_scale(None), 1.0)
        self.assertEqual(regen_braking_scale(21500), 1.0)
        self.assertEqual(regen_braking_scale(25500), 1.0)
        mid = regen_braking_scale(26350)
        self.assertTrue(0.25 < mid < 1.0)
        self.assertAlmostEqual(mid, 0.625, places=3)
        self.assertEqual(regen_braking_scale(27200), 0.25)
        self.assertEqual(regen_braking_scale(29000), 0.25)

    def test_turntable_indexer_slots_and_shortest_delta(self) -> None:
        idx = TurntableIndexer(zero_deg=15.0, direction=1)
        self.assertAlmostEqual(idx.slot_angle_deg(1), 15.0)
        self.assertAlmostEqual(idx.slot_angle_deg(2), 135.0)
        self.assertAlmostEqual(idx.slot_angle_deg(3), 255.0)
        self.assertAlmostEqual(idx.shortest_delta_deg(1, 2), 120.0)
        self.assertAlmostEqual(idx.shortest_delta_deg(1, 3), -120.0)
        self.assertAlmostEqual(idx.shortest_delta_deg(3, 1), 120.0)
        with self.assertRaises(ValueError):
            idx.slot_angle_deg(4)


if __name__ == "__main__":
    unittest.main()
