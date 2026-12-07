"""Pure odometry decomposition and noise/error math for go2edu_state_adapter."""
from dataclasses import dataclass
import math
import random
from typing import Optional, Tuple


def wrap_angle(angle: float) -> float:
    """Wrap angle in radians to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def extract_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    """Extract planar yaw from quaternion (x, y, z, w)."""
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def quat_multiply(
    q1: Tuple[float, float, float, float],
    q2: Tuple[float, float, float, float],
) -> Tuple[float, float, float, float]:
    """Multiply two (x, y, z, w) quaternions."""
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def decompose_planar_and_body(
    px: float,
    py: float,
    pz: float,
    qx: float,
    qy: float,
    qz: float,
    qw: float,
    origin_xy: Optional[Tuple[float, float]] = None,
):
    """Decompose 6-DOF body pose into (odom->base_footprint) and (base_footprint->base).

    Returns (ox, oy, yaw, yaw_quat, base_z, rp_quat).
    """
    yaw = extract_yaw(qx, qy, qz, qw)
    ox = px - origin_xy[0] if origin_xy is not None else px
    oy = py - origin_xy[1] if origin_xy is not None else py

    half = 0.5 * yaw
    y_qz = math.sin(half)
    y_qw = math.cos(half)
    yaw_quat = (0.0, 0.0, y_qz, y_qw)

    # inv(yaw_quat) * q_body removes planar yaw, keeping roll and pitch.
    rp_quat = (
        y_qw * qx + y_qz * qy,
        y_qw * qy - y_qz * qx,
        y_qw * qz - y_qz * qw,
        y_qw * qw + y_qz * qz,
    )
    return ox, oy, yaw, yaw_quat, pz, rp_quat


@dataclass
class NoiseConfig:
    enabled: bool = False
    pos_std_m: float = 0.0
    yaw_std_rad: float = 0.0
    vel_std: float = 0.0
    drift_vx_bias_mps: float = 0.0
    drift_wz_bias_rps: float = 0.0
    seed: int = 42


class OdomNoiseModel:
    """Optional Gaussian + drift noise injector for localization stress testing."""

    def __init__(self, cfg: NoiseConfig):
        self._cfg = cfg
        self._rng = random.Random(cfg.seed)
        self._drift_x = 0.0
        self._drift_y = 0.0
        self._drift_yaw = 0.0

    def apply(
        self,
        gt_x: float,
        gt_y: float,
        gt_yaw: float,
        gt_vx: float,
        gt_vy: float,
        gt_wz: float,
        dt: float,
    ):
        """Return (noisy_x, noisy_y, noisy_yaw, noisy_vx, noisy_vy, noisy_wz)."""
        if not self._cfg.enabled:
            return gt_x, gt_y, gt_yaw, gt_vx, gt_vy, gt_wz

        safe_dt = max(0.0, min(dt, 0.5))
        self._drift_yaw = wrap_angle(
            self._drift_yaw + self._cfg.drift_wz_bias_rps * safe_dt
        )
        eff_yaw = gt_yaw + self._drift_yaw
        self._drift_x += self._cfg.drift_vx_bias_mps * safe_dt * math.cos(eff_yaw)
        self._drift_y += self._cfg.drift_vx_bias_mps * safe_dt * math.sin(eff_yaw)

        nx = gt_x + self._drift_x + self._rng.gauss(0.0, self._cfg.pos_std_m)
        ny = gt_y + self._drift_y + self._rng.gauss(0.0, self._cfg.pos_std_m)
        nyaw = wrap_angle(
            gt_yaw + self._drift_yaw + self._rng.gauss(0.0, self._cfg.yaw_std_rad)
        )
        nvx = gt_vx + self._rng.gauss(0.0, self._cfg.vel_std)
        nvy = gt_vy + self._rng.gauss(0.0, self._cfg.vel_std)
        nwz = gt_wz + self._rng.gauss(0.0, self._cfg.vel_std)
        return nx, ny, nyaw, nvx, nvy, nwz


def compute_localization_error(
    est_x: float,
    est_y: float,
    est_yaw: float,
    gt_x: float,
    gt_y: float,
    gt_yaw: float,
):
    """Compute planar position and heading error between estimate and ground truth."""
    dx = est_x - gt_x
    dy = est_y - gt_y
    pos_err = math.hypot(dx, dy)
    yaw_err = wrap_angle(est_yaw - gt_yaw)
    return dx, dy, pos_err, yaw_err
