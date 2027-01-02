"""Offline unit tests for pc_remote/strafe_stabilizer.py."""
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
from strafe_stabilizer import StrafeStabilizer  # noqa: E402


class FakeOpsBridge:
    alive = True
    ops50 = False
    ops_v2 = False

    def __init__(self) -> None:
        self.ops_sample = None

    def publish_op1(self, now: float, tick_ms: int, x_mm: float, y_wire_mm: float, yaw_deg: float, cal: int = 0):
        # OP1 tuple: [mcu_tick, ops_tick, seq, x100, y100, raw_yaw_mdeg, comp_yaw_mdeg, bias, vx, vy, ax, ay, live, cal, ...]
        yaw_mdeg = int(round(yaw_deg * 1000))
        row = (
            tick_ms + 5,
            tick_ms,
            (tick_ms // 20) & 0xFFFF,
            int(round(x_mm * 100)),
            int(round(y_wire_mm * 100)),
            yaw_mdeg,
            yaw_mdeg,
            0,
            0,
            0,
            0,
            0,
            1,
            cal,
            0,
            1,
            tick_ms // 20,
            0,
            0,
            0,
            0,
            0,
        )
        self.ops_sample = (now, row)


class TestStrafeStabilizer(unittest.TestCase):
    def test_all_gear_scurve_preload_applies_at_30_and_80_rpm(self) -> None:
        cfg = drive.DriveConfig()
        br = FakeOpsBridge()
        for peak in (12, 30, 80):
            stab = StrafeStabilizer()
            req = drive.wheel_speeds(0, 1, 0, peak, cfg)
            br.publish_op1(1.0, 1000, 0.0, 0.0, 0.0, cal=0)
            out0 = stab.apply(1.0, {"left"}, cfg, req, req, br)
            self.assertLessEqual(max(abs(v) for v in out0.values()), min(peak, 6))
            br.publish_op1(1.16, 1160, 0.0, -5.0, 0.0, cal=0)
            out1 = stab.apply(1.16, {"left"}, cfg, req, req, br)
            self.assertLessEqual(max(abs(v) for v in out1.values()), min(peak, 16))

    def test_asymmetric_rf_lr_slip_closed_loop_converges_straight(self) -> None:
        """Reproduce Run 18/19 35% RF+LR traction deficit and verify straight lateral motion."""
        cfg = drive.DriveConfig()
        br = FakeOpsBridge()
        stab = StrafeStabilizer()
        req = drive.wheel_speeds(0, 1, 0, 60, cfg)  # left strafe at 60 RPM

        x_mm = 0.0
        y_wire_mm = 0.0  # -Y_wire is left
        yaw_deg = 0.0
        now = 10.0
        dt = 0.02
        mm_per_rpm_s = math.pi * 75.0 / 60.0

        # Simulate 2.5 s left strafe where RF+LR only delivers 65% of its nominal ground traction.
        for i in range(125):
            br.publish_op1(now, int(now * 1000), x_mm, y_wire_mm, yaw_deg, cal=0)
            out = stab.apply(now, {"left"}, cfg, req, req, br)
            # Pair A (LF, RR): traction 1.0, pushes (-X, +Y_left) when negative
            # Pair B (RF, LR): traction 0.65, pushes (+X, +Y_left) when positive
            va = 0.5 * (out["LF"] + out["RR"]) * mm_per_rpm_s * 1.0
            vb = 0.5 * (out["RF"] + out["LR"]) * mm_per_rpm_s * 0.65
            vx = 0.5 * (va + vb)
            vy_left = 0.5 * (vb - va)
            x_mm += vx * dt
            y_wire_mm -= vy_left * dt
            now += dt

        along_left_mm = -y_wire_mm
        self.assertGreater(along_left_mm, 220.0)
        # Without stabilizer, 35% traction loss produces >55 mm backward drift; with stabilizer, stays tight!
        self.assertLess(abs(x_mm), 12.0, f"excessive forward/aft drift x_mm={x_mm:.2f} over {along_left_mm:.1f} mm")
        self.assertGreater(stab.learned_k_diag, 0.02)

    def test_non_strafe_passes_through_unchanged(self) -> None:
        cfg = drive.DriveConfig()
        br = FakeOpsBridge()
        stab = StrafeStabilizer()
        req = drive.wheel_speeds(1, 0, 0, 50, cfg)
        out = stab.apply(1.0, {"forward"}, cfg, req, req, br)
        self.assertEqual(out, req)


if __name__ == "__main__":
    unittest.main()
