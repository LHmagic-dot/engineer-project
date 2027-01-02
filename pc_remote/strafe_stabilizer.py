"""All-speed lateral strafe (A/D) anti-slip breakaway & diagonal load balancer.

Specifically designed for the rigid 4-wheel Mecanum V5.9 robot where mounting
the 3-axis mechanical arm + spring locator module creates diagonal normal-force
asymmetry (LF+RR heavily loaded, RF+LR lightly loaded).

Key improvements over 1D high-cut lateral trim:
  1. All-gear S-curve static-friction breakaway (0..160 ms preload up to 14 RPM
     before ramping at 115 RPM/s) across EVERY speed tier (12..80 RPM) so the
     lighter RF+LR diagonal stays in static rolling contact instead of breaking
     into kinetic slip.
  2. Works with non-blocking OP1 (`bridge.ops_sample`) OR OP2 (`bridge.ops_link`)
     using relative `(x, y, raw_yaw)` from key-down origin — active in `--easy`
     mode even when OPS gyro bias calibration is not yet latched.
  3. Anti-slip common-mode moderation: when cross-velocity ratio indicates one
     diagonal is slipping, moderates common lateral RPM so the slipping pair
     regains traction instead of slashing the gripping pair by 66%.
  4. Bounded push-pull diagonal balancing (`+-28%`) + heading hold (`+-6 RPM`)
     + user `strafe_a_pct`/`strafe_d_pct` feedforward + online learned `k_diag`
     (persisted across consecutive A/D presses within the session).
  5. Never raises a false `emergency_stop` during manual lateral driving.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import drive
from heading_assist import TURN, angle
from line_monitor import course, project, world_vector

# Chassis-frame diagonal pair signs for lateral motion:
# LF (-1) & RR (-1) push (-X, +Y_left) on left strafe;
# RF (+1) & LR (+1) push (+X, +Y_left) on left strafe.
PAIR_A = ("LF", "RR")
PAIR_B = ("RF", "LR")


def _clamp(val: float, limit: float) -> float:
    return max(-limit, min(limit, val))


def read_live_ops_pose(bridge, now: float):
    """Return latest live OPS tuple `(a[0..21])` from OP2 or OP1 without requiring LG."""
    if bridge is None or not getattr(bridge, "alive", False):
        return None
    if getattr(bridge, "ops50", False) or getattr(bridge, "ops_v2", False):
        link = getattr(bridge, "ops_link", None)
        sample = link.read()[1] if link is not None else None
    else:
        sample = getattr(bridge, "ops_sample", None)
    if not sample:
        return None
    stamp, a = sample
    if not a or len(a) < 16 or not a[12]:
        return None
    age_ms = ((a[0] - a[1]) & 0xFFFFFFFF) + max(0.0, now - stamp) * 1000.0
    if age_ms >= 260.0:
        return None
    return a


@dataclass(frozen=True)
class StrafeStatus:
    active: bool = False
    direction: str = ""
    along_mm: float = 0.0
    cross_mm: float = 0.0
    yaw_err_deg: float = 0.0
    slip_scale: float = 1.0
    diag_bias: float = 0.0
    learned_k_diag: float = 0.0


class StrafeStabilizer:
    """Stateful lateral strafe shaper & closed-loop OPS/encoder balancer."""

    PRELOAD_S = 0.160
    PRELOAD_RPM = 14.0
    RAMP_RPM_S = 115.0
    MAX_DIAG_FRAC = 0.38
    MAX_LEARNED_K = 0.32
    MAX_YAW_TRIM_RPM = 6.0

    def __init__(self) -> None:
        self.learned_k_diag: float = 0.0  # + reduces PAIR_A (LF+RR) relative to PAIR_B (RF+LR)
        self.reset_leg()

    def reset_leg(self) -> None:
        self._dir: str = ""
        self._started: float | None = None
        self._origin = None
        self._vector = None
        self._ref_yaw_mdeg: int | None = None
        self._prev_pose = None
        self._along_mm: float = 0.0
        self._cross_mm: float = 0.0
        self._v_along: float = 0.0
        self._v_cross: float = 0.0
        self._yaw_err_deg: float = 0.0
        self._yaw_rate_deg_s: float = 0.0
        self._integral_mm_s: float = 0.0
        self._slip_scale: float = 1.0
        self._last_diag_bias: float = 0.0

    def status(self) -> StrafeStatus:
        return StrafeStatus(
            active=bool(self._dir),
            direction=self._dir,
            along_mm=round(self._along_mm, 2),
            cross_mm=round(self._cross_mm, 2),
            yaw_err_deg=round(self._yaw_err_deg, 2),
            slip_scale=round(self._slip_scale, 3),
            diag_bias=round(self._last_diag_bias, 3),
            learned_k_diag=round(self.learned_k_diag, 4),
        )

    def apply(
        self,
        now: float,
        active: set[str] | frozenset[str],
        cfg: drive.DriveConfig,
        requested: dict[str, int],
        planned: dict[str, int],
        bridge,
    ) -> dict[str, int]:
        """Stabilize pure left (`A`) or right (`D`) lateral strafe across all speeds."""
        if active not in ({"left"}, {"right"}) or cfg.strafe_swap:
            if self._dir:
                self.reset_leg()
            return planned

        direction = "left" if "left" in active else "right"
        if direction != self._dir:
            self.reset_leg()
            self._dir = direction
            self._started = now

        elapsed = max(0.0, now - (self._started or now))
        req_peak = max((abs(v) for v in requested.values()), default=0)
        if req_peak <= 0:
            return planned

        # 1. All-gear S-curve static-friction breakaway (works from 12 to 80 RPM).
        if elapsed < self.PRELOAD_S:
            u = elapsed / self.PRELOAD_S
            smooth = u * u * (3.0 - 2.0 * u)
            env_peak = max(4.0, min(float(req_peak), self.PRELOAD_RPM) * smooth)
        else:
            env_peak = min(
                float(req_peak),
                min(float(req_peak), self.PRELOAD_RPM) + self.RAMP_RPM_S * (elapsed - self.PRELOAD_S),
            )

        # 2. Live non-blocking OPS feedback (works with OP1 or OP2, calibrated or raw).
        pose = read_live_ops_pose(bridge, now)
        unit = course(active)
        if pose is not None:
            if self._origin is None:
                self._origin = pose[3:5]
                self._ref_yaw_mdeg = pose[6] if pose[13] else pose[5]
                self._vector = world_vector(unit, pose[5])
                self._prev_pose = pose
            else:
                dt_ms = (pose[1] - self._prev_pose[1]) & 0xFFFFFFFF
                if 0 < dt_ms < 250:
                    dt_s = dt_ms * 0.001
                    along, cross = project(self._origin, self._vector, pose)
                    cur_yaw = pose[6] if pose[13] else pose[5]
                    yaw_err = angle(self._ref_yaw_mdeg - cur_yaw) * 0.001
                    inst_va = (along - self._along_mm) / dt_s
                    inst_vc = (cross - self._cross_mm) / dt_s
                    inst_yr = (yaw_err - self._yaw_err_deg) / dt_s
                    alpha = dt_s / (0.06 + dt_s)
                    self._v_along += alpha * (inst_va - self._v_along)
                    self._v_cross += alpha * (inst_vc - self._v_cross)
                    self._yaw_rate_deg_s += alpha * (inst_yr - self._yaw_rate_deg_s)
                    self._along_mm, self._cross_mm = along, cross
                    self._yaw_err_deg = yaw_err
                    self._prev_pose = pose

                    # Anti-slip common-mode moderation: if lateral drift angle exceeds ~17 deg,
                    # smoothly moderate common peak so the lighter diagonal regains static grip.
                    slip_ratio = abs(self._v_cross) / max(35.0, abs(self._v_along))
                    if slip_ratio > 0.30 and abs(self._v_cross) > 12.0:
                        target_scale = max(0.55, 1.0 - 0.85 * (slip_ratio - 0.30))
                        self._slip_scale += min(1.0, dt_s * 4.5) * (target_scale - self._slip_scale)
                    else:
                        self._slip_scale += min(1.0, dt_s * 2.0) * (1.0 - self._slip_scale)

                    # Integral cross-track error (bounded) + slow online diagonal grip learning.
                    if abs(self._cross_mm) > 0.6:
                        self._integral_mm_s = _clamp(
                            self._integral_mm_s + _clamp(self._cross_mm, 18.0) * dt_s, 14.0
                        )
                    # Sign convention: on left strafe (+Y_left), cross > 0 means backward (-X) drift,
                    # meaning PAIR_A (LF+RR) dominates over PAIR_B (RF+LR).
                    # On right strafe (-Y_left), cross > 0 means forward (+X) drift,
                    # STILL meaning PAIR_A (LF+RR) dominates over PAIR_B (RF+LR)!
                    if abs(self._v_along) > 25.0 and abs(self._yaw_err_deg) < 2.0:
                        err_sign_bias = _clamp(self._cross_mm * 0.012 + self._v_cross * 0.0025, 0.25)
                        self.learned_k_diag = _clamp(
                            self.learned_k_diag + 0.35 * dt_s * (err_sign_bias - self.learned_k_diag),
                            self.MAX_LEARNED_K,
                        )

        # 3. Combine user trim + learned diagonal ratio + closed-loop cross-track PD/I.
        user_trim_pct = cfg.strafe_a_pct if direction == "left" else cfg.strafe_d_pct
        # User trim UI: "偏前调负，偏后调正". On left strafe, cross>0 is backward (+),
        # on right strafe, cross>0 is forward (-).
        user_ff = (user_trim_pct * 0.01) * (1.0 if direction == "left" else -1.0)
        pid_fb = _clamp(
            0.024 * self._cross_mm + 0.0045 * self._v_cross + 0.015 * self._integral_mm_s,
            self.MAX_DIAG_FRAC,
        )
        diag_bias = _clamp(self.learned_k_diag + user_ff + pid_fb, self.MAX_DIAG_FRAC)
        self._last_diag_bias = diag_bias

        # 4. Bounded heading hold (works across all gears).
        yaw_trim = _clamp(
            2.4 * self._yaw_err_deg - 0.28 * self._yaw_rate_deg_s,
            min(self.MAX_YAW_TRIM_RPM, max(2.0, env_peak * 0.18)),
        )
        if abs(self._yaw_err_deg) < 0.20 and abs(self._yaw_rate_deg_s) < 1.5:
            yaw_trim = 0.0

        # 5. Compute push-pull balanced wheel RPMs respecting `planned` cap and sign.
        base_peak = min(env_peak * self._slip_scale, float(max(abs(v) for v in planned.values()) or req_peak))
        max_allowed = min(float(cfg.max_rpm), float(cfg.strafe_rpm), float(req_peak))

        out: dict[str, int] = {}
        for w, req_v in requested.items():
            if req_v == 0:
                out[w] = 0
                continue
            sign = 1 if req_v > 0 else -1
            # Positive diag_bias -> gently reduce PAIR_A (LF+RR) and boost PAIR_B (RF+LR) within max_allowed.
            pair_scale = (1.0 - diag_bias) if w in PAIR_A else (1.0 + 0.55 * diag_bias)
            mag = min(max_allowed, max(3.0, base_peak * pair_scale))
            rpm_f = sign * mag + TURN[w] * yaw_trim
            # Never reverse a driven wheel's commanded sign during pure strafe.
            if rpm_f * sign < 2.0:
                rpm_f = sign * 2.0
            out[w] = int(round(_clamp(rpm_f, max_allowed)))
        return out
