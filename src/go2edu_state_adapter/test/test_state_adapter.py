import math
from go2edu_state_adapter.odom_math import (
    NoiseConfig,
    OdomNoiseModel,
    compute_localization_error,
    decompose_planar_and_body,
    quat_multiply,
)


def _euler_to_quat(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def test_decompose_reconstructs_full_orientation():
    q_body = _euler_to_quat(0.12, -0.08, 1.05)
    ox, oy, yaw, yaw_quat, bz, rp_quat = decompose_planar_and_body(
        2.5, -1.2, 0.28, *q_body, origin_xy=(0.5, -0.2)
    )
    assert math.isclose(ox, 2.0, abs_tol=1e-9)
    assert math.isclose(oy, -1.0, abs_tol=1e-9)
    assert math.isclose(bz, 0.28, abs_tol=1e-9)
    assert math.isclose(yaw, 1.05, abs_tol=1e-6)

    reconstructed = quat_multiply(yaw_quat, rp_quat)
    for a, b in zip(reconstructed, q_body):
        assert math.isclose(a, b, abs_tol=1e-6)


def test_noise_disabled_gives_zero_error():
    model = OdomNoiseModel(NoiseConfig(enabled=False, pos_std_m=0.05, drift_vx_bias_mps=0.2))
    x, y, yaw, vx, vy, wz = model.apply(1.0, 2.0, 0.5, 0.3, 0.0, 0.1, 0.02)
    assert (x, y, yaw, vx, vy, wz) == (1.0, 2.0, 0.5, 0.3, 0.0, 0.1)
    _, _, pos_err, yaw_err = compute_localization_error(x, y, yaw, 1.0, 2.0, 0.5)
    assert pos_err == 0.0
    assert yaw_err == 0.0


def test_noise_enabled_produces_bounded_nonzero_error():
    model = OdomNoiseModel(
        NoiseConfig(
            enabled=True,
            pos_std_m=0.02,
            yaw_std_rad=0.01,
            vel_std=0.01,
            drift_vx_bias_mps=0.10,
            drift_wz_bias_rps=0.05,
            seed=7,
        )
    )
    x, y, yaw, _, _, _ = model.apply(1.0, 2.0, 0.5, 0.2, 0.0, 0.0, 0.5)
    _, _, pos_err, yaw_err = compute_localization_error(x, y, yaw, 1.0, 2.0, 0.5)
    assert pos_err > 0.0
    assert abs(yaw_err) > 0.0
