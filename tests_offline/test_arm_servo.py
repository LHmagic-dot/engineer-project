"""Offline closed-loop unit tests for pc_remote/arm_servo.py."""
from __future__ import annotations

import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
PC_REMOTE = ROOT / "pc_remote"
if str(PC_REMOTE) not in sys.path:
    sys.path.insert(0, str(PC_REMOTE))

from arm_servo import ArmPoseState, ArmSoftLimits, ThreeAxisPositionServo  # noqa: E402


class TestArmServo(unittest.TestCase):
    def _simulate(self, target: tuple[int, int, int], tier: str) -> tuple[ArmPoseState, float, tuple[float, float, float]]:
        servo = ThreeAxisPositionServo(*target, tier=tier)
        yaw = 0.0
        lift = 0.0
        ext = 0.0
        v_yaw = 0.0
        v_lift = 0.0
        v_ext = 0.0
        peak_overshoot = [0.0, 0.0, 0.0]
        now = 0.0
        dt = 0.02

        for _ in range(380):
            st = ArmPoseState(
                yaw_mrad=int(round(yaw)),
                lift_counts=int(round(lift)),
                extend_counts=int(round(ext)),
                yaw_vel_mrad_s=int(round(v_yaw)),
                lift_rpm10=int(round(v_lift / 6.0)),
                extend_rpm10=int(round(v_ext / 6.0)),
            )
            ey, el, ee = servo.step(now, st)
            if servo.phase in ("done", "fault"):
                break
            # First-order velocity plant matching firmware accel smoothing.
            v_yaw += (ey * servo.YAW_MRAD_S_PER_EFFORT - v_yaw) * min(1.0, dt * 12.0)
            v_lift += (el * servo.LIFT_COUNTS_S_PER_EFFORT - v_lift) * min(1.0, dt * 14.0)
            v_ext += (ee * servo.EXTEND_COUNTS_S_PER_EFFORT - v_ext) * min(1.0, dt * 14.0)
            yaw += v_yaw * dt
            lift += v_lift * dt
            ext += v_ext * dt
            for idx, (val, tgt) in enumerate(((yaw, target[0]), (lift, target[1]), (ext, target[2]))):
                if tgt > 0 and val > tgt:
                    peak_overshoot[idx] = max(peak_overshoot[idx], val - tgt)
                elif tgt < 0 and val < tgt:
                    peak_overshoot[idx] = max(peak_overshoot[idx], tgt - val)
            now += dt

        self.assertEqual(servo.phase, "done", f"tier={tier} fault={servo.fault}")
        final = ArmPoseState(int(round(yaw)), int(round(lift)), int(round(ext)))
        return final, now, tuple(peak_overshoot)

    def test_all_three_speed_tiers_hit_sub_mm_precision_with_competition_cycle_time(self) -> None:
        # 90 deg yaw (1571 mrad), 120 mm lift (54000 counts @ 8mm/rev), 150 mm extend (9000 counts @ 60mm/rev)
        target = (1571, 54000, 9000)
        final_comp, t_comp, ov_comp = self._simulate(target, "COMPETITION")
        self.assertLess(t_comp, 4.5, f"competition 3-axis cycle too slow: {t_comp:.2f}s")
        self.assertLessEqual(abs(final_comp.yaw_mrad - target[0]), 3)
        self.assertLessEqual(abs(final_comp.lift_counts - target[1]), 90)
        self.assertLessEqual(abs(final_comp.extend_counts - target[2]), 15)
        self.assertLessEqual(ov_comp[0], 8.0)

        # Fine docking move: 10 deg yaw, 10 mm lift (4500 counts), 15 mm extend (900 counts)
        fine_target = (-175, 4500, -900)
        final_fine, _, _ = self._simulate(fine_target, "FINE")
        self.assertLessEqual(abs(final_fine.yaw_mrad - fine_target[0]), 3)
        self.assertLessEqual(abs(final_fine.lift_counts - fine_target[1]), 90)
        self.assertLessEqual(abs(final_fine.extend_counts - fine_target[2]), 15)

    def test_soft_limits_reject_out_of_range_target_and_state(self) -> None:
        lim = ArmSoftLimits(yaw_min_mrad=-1000, yaw_max_mrad=1000)
        with self.assertRaises(ValueError):
            ThreeAxisPositionServo(1200, 0, 0, soft_limits=lim)
        servo = ThreeAxisPositionServo(500, 0, 0, soft_limits=lim)
        eff = servo.step(0.0, ArmPoseState(1100, 0, 0))
        self.assertEqual(eff, (0, 0, 0))
        self.assertEqual(servo.phase, "fault")
        self.assertIn("软限位", servo.fault or "")


if __name__ == "__main__":
    unittest.main()
