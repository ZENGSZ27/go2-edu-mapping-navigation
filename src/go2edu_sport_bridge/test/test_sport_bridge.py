import json
import math
import pytest

from go2edu_sport_bridge.sport_interface import (
    HARDWARE_DEFAULT_LIMITS,
    BridgeLimits,
    HardwareBackendDisabledError,
    HardwareSportBridgeSkeleton,
    UnitreeSportClientSpec,
    assert_high_level_only,
    compute_hardware_action,
    sanitize_and_clamp_twist,
    validate_backend,
)


def test_simulation_backend_allowed_and_clamps_twist():
    assert validate_backend('simulation') == 'simulation'
    limits = BridgeLimits(vx_min=-0.25, vx_max=0.42, vy_max=0.20, wz_max=0.75)
    vx, vy, wz = sanitize_and_clamp_twist(0.9, math.nan, -1.5, limits)
    assert math.isclose(vx, 0.42)
    assert vy == 0.0
    assert math.isclose(wz, -0.75)


def test_hardware_backend_requires_explicit_unlock_and_blocks_lowcmd():
    with pytest.raises(HardwareBackendDisabledError):
        validate_backend('hardware')
    with pytest.raises(HardwareBackendDisabledError):
        validate_backend('real_robot', allow_hardware=True)

    assert validate_backend('hardware', allow_hardware=True) == 'hardware'
    assert_high_level_only('/api/sport/request')
    with pytest.raises(HardwareBackendDisabledError):
        assert_high_level_only('/lowcmd')


def test_compute_hardware_action_clamps_timeouts_and_estop():
    act, cmd = compute_hardware_action(
        0.55, 0.25, -0.90, 0.05, 0.50, False, False, HARDWARE_DEFAULT_LIMITS
    )
    assert act == 'MOVE'
    assert cmd == pytest.approx((0.30, 0.15, -0.50))

    act, _ = compute_hardware_action(
        0.004, 0.0, 0.0, 0.05, 0.50, False, True, HARDWARE_DEFAULT_LIMITS
    )
    assert act == 'STOP'

    act, _ = compute_hardware_action(
        0.25, 0.0, 0.0, 0.75, 0.50, False, True, HARDWARE_DEFAULT_LIMITS
    )
    assert act == 'STOP'

    act, _ = compute_hardware_action(
        0.25, 0.0, 0.0, 0.05, 0.50, True, False, HARDWARE_DEFAULT_LIMITS
    )
    assert act == 'STOP'

    act, _ = compute_hardware_action(
        0.0, 0.0, 0.0, 0.75, 0.50, False, False, HARDWARE_DEFAULT_LIMITS
    )
    assert act == 'IDLE'


def test_hardware_skeleton_schema_and_tx_refusal():
    move_payload = UnitreeSportClientSpec.build_move_payload(0.3, -0.1, 0.4)
    assert move_payload['api_id'] == 1008
    assert json.loads(move_payload['parameter']) == {'x': 0.3, 'y': -0.1, 'z': 0.4}

    stop_payload = UnitreeSportClientSpec.build_stop_payload()
    assert stop_payload['api_id'] == 1003

    skeleton = HardwareSportBridgeSkeleton()
    with pytest.raises(HardwareBackendDisabledError):
        skeleton.assert_topic_allowed('/api/sport/request')
    with pytest.raises(HardwareBackendDisabledError):
        skeleton.assert_topic_allowed('/lowcmd')
    with pytest.raises(HardwareBackendDisabledError):
        skeleton.send_move(0.2, 0.0, 0.0)
    with pytest.raises(HardwareBackendDisabledError):
        skeleton.send_stop()
    with pytest.raises(HardwareBackendDisabledError):
        skeleton.publish_sport_request(move_payload)
    with pytest.raises(HardwareBackendDisabledError):
        skeleton.publish_lowcmd({})
