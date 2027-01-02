"""Offline closed-loop plant tests for pc_remote/ops_navigator.py (no hardware)."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
for p in (ROOT / "pc_remote", ROOT / "tests_offline"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import drive  # noqa: E402
from heading_assist import angle  # noqa: E402
from line_assist import ZERO, clamp  # noqa: E402
import ops_navigator as nav  # noqa: E402
from race_line import MM_PER_RPM_S  # noqa: E402
from test_line_assist import components  # noqa: E402
from wheel_sync import COUNTS_PER_RPM_S  # noqa: E402


class FakeMotor:
    def __init__(self, mid: int):
        self.id = mid
        self.rpm = 0
        self.target_rpm = 0
        self.speed_at = 0.0
        self.position = 0
        self.position_sample = (0.0, 0)
        self.position_pair = ((0.0, 0), (0.0, 0))


class PlantSim:
    """Simulated 4-wheel Mecanum + OPS50 vehicle for autonomous navigator tests."""

    def __init__(self, *, bias: float = 0.015, slew_rpm_s: float = 160.0, stalled: bool = False):
        self.bias = bias
        self.slew = slew_rpm_s
        self.stalled = stalled
        self.cfg = drive.DriveConfig(gears=[20, 40, 80], max_rpm=120, acc=10, strafe_rpm=80)
        self.motors = {mid: FakeMotor(mid) for mid in range(1, 5)}
        self.now = 10.0
        self.mcu_ms = 10000
        self.ops_ms = 10000
        self.seq = 100
        self.frames = 100
        self.x_mm = 0.0
        self.y_mm = 0.0
        self.yaw_deg = 0.0
        self.rpm = ZERO.copy()
        self.counts = {w: 0.0 for w in drive.WHEELS}
        self.cmd = ZERO.copy()
        self.bridge = SimpleNamespace(
            alive=True,
            encoder_v1=True,
            ops50=True,
            ops_v2=False,
            ops_trip=False,
            wheel_timeout=False,
            can2_health=None,
            encoder_link=SimpleNamespace(check=lambda **kw: (None, ("enc", 1))),
            ops_link=SimpleNamespace(read=self._read_ops),
        )
        self._publish_sensors(first=True)

    def _read_ops(self):
        return 0, self._snapshot

    def _publish_sensors(self, first: bool = False):
        raw_yaw = angle(round(self.yaw_deg * 1000))
        pose = (
            self.mcu_ms,
            self.ops_ms,
            self.seq,
            round(self.x_mm * 100),
            round(self.y_mm * 100),
            raw_yaw,
            raw_yaw,
            0,
            0,
            0,
            0,
            0,
            1,  # valid
            1,  # calibrated
            2,  # zero-speed verified
            1,  # epoch
            self.frames,
            0,
            0,
            0,
            0,
            0,
        )
        self._snapshot = (self.now, pose)
        for w, mid in drive.WHEEL_ID.items():
            m = self.motors[mid]
            sign = -1 if self.cfg.reverse[w] else 1
            m.rpm = sign * round(self.rpm[w])
            m.target_rpm = sign * round(self.cmd[w])
            m.speed_at = self.now
            pos_int = sign * round(self.counts[w])
            m.position = pos_int
            prev = m.position_sample
            new_sample = (self.now, pos_int)
            if first:
                m.position_pair = ((self.now - 0.06, pos_int), new_sample)
            else:
                # Keep pair spacing >= 0.05 s so _is_settled can verify 50..360 ms window
                if self.now - prev[0] >= 0.05:
                    m.position_pair = (prev, new_sample)
                    m.position_sample = new_sample
                else:
                    m.position_pair = (m.position_pair[0], new_sample)

    def advance(self, dt: float = 0.02):
        self.now += dt
        ms = round(dt * 1000)
        self.mcu_ms += ms
        self.ops_ms += ms
        self.seq = (self.seq + 1) & 0xFFFF
        self.frames += 1

        effective = {}
        for w in drive.WHEELS:
            old = self.rpm[w]
            self.rpm[w] = old + clamp(self.cmd[w] - old, self.slew * dt)
            mean_rpm = 0.5 * (old + self.rpm[w])
            self.counts[w] += mean_rpm * COUNTS_PER_RPM_S * dt
            effective[w] = mean_rpm * (0.96 if w in ("RF", "LR") else 1.0)

        vx, vy, spin = components(effective)
        if not self.stalled:
            v_fwd = vx * MM_PER_RPM_S
            v_left = vy * MM_PER_RPM_S
            dyaw = dt * (math.degrees(spin * MM_PER_RPM_S / 197.5) + (self.bias * 4.0 if abs(v_fwd) > 6 else 0.0))
            hdg = math.radians(self.yaw_deg + 0.5 * dyaw)
            c, s = math.cos(hdg), math.sin(hdg)
            # Match line_monitor.world_vector: forward -> (c, -s), left -> (-s, -c)
            dx = dt * (v_fwd * c - v_left * s - self.bias * v_left)
            dy = dt * (-v_fwd * s - v_left * c + self.bias * v_fwd)
            self.x_mm += dx
            self.y_mm += dy
            self.yaw_deg += dyaw
        self._publish_sensors()

    @property
    def stopped(self) -> bool:
        return all(abs(self.rpm[w]) < 0.5 and self.cmd[w] == 0 for w in drive.WHEELS)


class TestOpsNavigator(unittest.TestCase):
    def test_plan_body_segments_cardinal_and_split(self):
        segs, res = nav.plan_body_segments(2600.0, 45.0)
        self.assertEqual([(s.direction, s.distance_mm) for s in segs], [("forward", 1300.0), ("forward", 1300.0)])
        self.assertEqual(res, (0.0, 45.0))

        segs2, res2 = nav.plan_body_segments(-500.0, -320.0, prefer_cardinal=True)
        self.assertEqual([(s.direction, s.distance_mm) for s in segs2], [("back", 500.0), ("right", 320.0)])
        self.assertEqual(res2, (0.0, 0.0))

    def test_single_800mm_segment_closed_loop_and_settle(self):
        sim = PlantSim(bias=0.015)
        runner = nav.SegmentRunner("forward", 800.0)
        with patch("ops_guard.time.monotonic", side_effect=lambda: sim.now):
            for _ in range(500):
                _, out = runner.step(sim.now, sim.cfg, sim.bridge, sim.motors, sim.stopped)
                sim.cmd = out
                if runner.phase in ("done", "fault"):
                    break
                sim.advance(0.02)
        self.assertEqual(runner.phase, "done", f"fault={runner.fault}")
        self.assertIsNotNone(runner.settled)
        self.assertTrue(runner.settled["distance_stop"])
        self.assertLess(abs(runner.settled["along_mm"] - 800.0), 8.0)
        self.assertLess(abs(runner.settled["cross_mm"]), 4.0)

    def test_pose_navigator_replan_compensates_leg1_cross_offset(self):
        sim = PlantSim(bias=0.012)
        navigator = nav.PoseNavigator(600.0, 400.0, prefer_cardinal=True, replan_between_segments=True)
        with patch("ops_guard.time.monotonic", side_effect=lambda: sim.now):
            for _ in range(1500):
                _, out = navigator.step(sim.now, sim.cfg, sim.bridge, sim.motors, sim.stopped)
                sim.cmd = out
                if navigator.phase in ("done", "fault"):
                    break
                sim.advance(0.02)
        self.assertEqual(navigator.phase, "done", f"fault={navigator.fault}")
        self.assertEqual(len(navigator.completed_segments), 2)
        # In OPS wire convention: forward = +X, left = -Y
        self.assertLess(abs(sim.x_mm - 600.0), 10.0)
        self.assertLess(abs((-sim.y_mm) - 400.0), 10.0)

    def test_pose_navigator_pre_align_translate_and_post_turn(self):
        sim = PlantSim(bias=0.0)
        sim.yaw_deg = 5.2
        sim._publish_sensors(first=True)
        navigator = nav.PoseNavigator(
            500.0,
            0.0,
            align_start_yaw_deg=0.0,
            target_yaw_deg=90.0,
        )
        with patch("ops_guard.time.monotonic", side_effect=lambda: sim.now):
            for _ in range(1800):
                _, out = navigator.step(sim.now, sim.cfg, sim.bridge, sim.motors, sim.stopped)
                sim.cmd = out
                if navigator.phase in ("done", "fault"):
                    break
                sim.advance(0.02)
        self.assertEqual(navigator.phase, "done", f"fault={navigator.fault}")
        self.assertEqual(len(navigator.completed_turns), 2)
        self.assertEqual(len(navigator.completed_segments), 1)
        self.assertLess(abs(sim.x_mm - 500.0), 10.0)
        self.assertLess(abs(sim.y_mm), 6.0)
        self.assertLess(abs(sim.yaw_deg - 90.0), 1.0)

    def test_cancel_stops_and_settles_cleanly(self):
        sim = PlantSim(bias=0.0)
        runner = nav.SegmentRunner("forward", 800.0)
        with patch("ops_guard.time.monotonic", side_effect=lambda: sim.now):
            for i in range(400):
                if i == 30:
                    _, out = runner.cancel(sim.now, "测试急停")
                else:
                    _, out = runner.step(sim.now, sim.cfg, sim.bridge, sim.motors, sim.stopped)
                sim.cmd = out
                if runner.phase in ("cancelled", "fault"):
                    break
                sim.advance(0.02)
        self.assertEqual(runner.phase, "cancelled", f"fault={runner.fault}")
        self.assertIsNotNone(runner.settled)
        self.assertFalse(runner.settled["distance_stop"])

    def test_stalled_ground_triggers_disagreement_fault(self):
        sim = PlantSim(bias=0.0, stalled=True)
        runner = nav.SegmentRunner("forward", 800.0)
        with patch("ops_guard.time.monotonic", side_effect=lambda: sim.now):
            for _ in range(300):
                _, out = runner.step(sim.now, sim.cfg, sim.bridge, sim.motors, sim.stopped)
                sim.cmd = out
                if runner.phase == "fault":
                    break
                sim.advance(0.02)
        self.assertEqual(runner.phase, "fault")
        self.assertIn("推进", runner.fault or "")

    def test_rejects_start_when_not_stopped(self):
        sim = PlantSim()
        runner = nav.SegmentRunner("forward", 500.0)
        goal, out = runner.step(sim.now, sim.cfg, sim.bridge, sim.motors, stopped=False)
        self.assertEqual(runner.phase, "fault")
        self.assertEqual(out, ZERO)
        self.assertEqual(goal, ZERO)

    def test_regen_vbus_guard_softens_braking_deceleration(self):
        sim = PlantSim(bias=0.0)
        runner = nav.SegmentRunner("forward", 600.0)
        with patch("ops_guard.time.monotonic", side_effect=lambda: sim.now):
            for _ in range(900):
                # Inject elevated regenerative VBUS (26.8 V) on ID2 once approaching stop.
                for mid, m in sim.motors.items():
                    m.bus_sample = (sim.now, 26800 if (mid == 2 and sim.x_mm > 350.0) else 22400)
                _, out = runner.step(sim.now, sim.cfg, sim.bridge, sim.motors, sim.stopped)
                sim.cmd = out
                if runner.phase in ("done", "fault"):
                    break
                sim.advance(0.02)
        self.assertEqual(runner.phase, "done", f"fault={runner.fault}")
        self.assertGreater(runner.regen_braking_events, 0)
        self.assertLess(abs(sim.x_mm - 600.0), 10.0)

    def test_arm_posture_derates_peak_wheel_speed(self):
        from v59_kinematics import ArmPosture

        sim = PlantSim(bias=0.0)
        posture = ArmPosture(lift_mm=180.0, extend_mm=160.0, yaw_deg=90.0, carrying_payload=True)
        runner = nav.SegmentRunner("forward", 500.0, arm_posture=posture)
        max_seen = 0
        with patch("ops_guard.time.monotonic", side_effect=lambda: sim.now):
            for _ in range(900):
                _, out = runner.step(sim.now, sim.cfg, sim.bridge, sim.motors, sim.stopped)
                max_seen = max(max_seen, *(abs(v) for v in out.values()))
                sim.cmd = out
                if runner.phase in ("done", "fault"):
                    break
                sim.advance(0.02)
        self.assertEqual(runner.phase, "done", f"fault={runner.fault}")
        self.assertLessEqual(max_seen, runner.dynamics.max_translate_rpm)
        self.assertLess(max_seen, 80)
        self.assertLess(abs(sim.x_mm - 500.0), 10.0)


if __name__ == "__main__":
    unittest.main()
