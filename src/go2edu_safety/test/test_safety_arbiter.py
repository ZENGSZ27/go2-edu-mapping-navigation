import math

from go2edu_safety.safety_logic import (
    DynamicObstacleState,
    SafetyArbiterLogic,
    SafetyConfig,
    ScanMetrics,
    compute_dynamic_evasion_cmd,
    compute_scan_metrics,
    select_cmd_source,
)


def _make_cfg() -> SafetyConfig:
    return SafetyConfig()


def test_sensor_timeout_forces_zero_stop():
    cfg = _make_cfg()
    arbiter = SafetyArbiterLogic(cfg)
    metrics = ScanMetrics(front_min_m=3.0, omni_min_m=3.0)

    # Stale scan > 0.38s must stop immediately
    for stale_age in (0.40, 0.55):
        dec = arbiter.evaluate(
            raw_vx=0.35, raw_vy=0.0, raw_wz=0.2, dt=0.02,
            estop_active=False, cmd_age_sec=0.05, has_cmd=True,
            scan_age_sec=stale_age, has_scan=True, metrics=metrics,
        )
        assert dec.state == 'SENSOR_TIMEOUT'
        assert dec.vx == 0.0 and dec.vy == 0.0 and dec.wz == 0.0


def test_hysteresis_slowdown_and_stop_prevent_chattering():
    cfg = _make_cfg()
    arbiter = SafetyArbiterLogic(cfg)

    # Clear path -> NORMAL
    dec = arbiter.evaluate(
        0.40, 0.0, 0.0, 0.5, False, 0.02, True, 0.05, True,
        ScanMetrics(front_min_m=1.20, omni_min_m=1.20),
    )
    assert dec.state == 'NORMAL'
    assert math.isclose(dec.vx, 0.40, abs_tol=1e-6)

    # Enter SLOWDOWN (< 0.62m)
    dec = arbiter.evaluate(
        0.40, 0.0, 0.0, 0.5, False, 0.02, True, 0.05, True,
        ScanMetrics(front_min_m=0.55, omni_min_m=0.55),
    )
    assert dec.state == 'SLOWDOWN'
    assert 0.0 < dec.vx < 0.40

    # At 0.65m (between 0.62 and release 0.68) stays in SLOWDOWN
    dec = arbiter.evaluate(
        0.40, 0.0, 0.0, 0.5, False, 0.02, True, 0.05, True,
        ScanMetrics(front_min_m=0.65, omni_min_m=0.65),
    )
    assert dec.state == 'SLOWDOWN'

    # Enter OBSTACLE_STOP (< 0.42m)
    dec = arbiter.evaluate(
        0.40, 0.0, 0.0, 0.5, False, 0.02, True, 0.05, True,
        ScanMetrics(front_min_m=0.38, omni_min_m=0.38),
    )
    assert dec.state == 'OBSTACLE_STOP'
    assert dec.vx == 0.0 and dec.wz == 0.0

    # At 0.45m (between 0.42 and release 0.48) remains stopped
    dec = arbiter.evaluate(
        0.40, 0.0, 0.0, 0.5, False, 0.02, True, 0.05, True,
        ScanMetrics(front_min_m=0.45, omni_min_m=0.45),
    )
    assert dec.state == 'OBSTACLE_STOP'

    # Above 0.68m returns to NORMAL
    dec = arbiter.evaluate(
        0.40, 0.0, 0.0, 0.5, False, 0.02, True, 0.05, True,
        ScanMetrics(front_min_m=0.75, omni_min_m=0.75),
    )
    assert dec.state == 'NORMAL'


def test_omni_stop_allows_clear_backward_recovery():
    cfg = _make_cfg()
    arbiter = SafetyArbiterLogic(cfg)
    # Close side/front obstacle (< omni_stop 0.22m), but rear is completely clear
    metrics = ScanMetrics(front_min_m=0.20, rear_min_m=2.00, omni_min_m=0.20)
    dec_fwd = arbiter.evaluate(
        0.25, 0.0, 0.0, 0.5, False, 0.02, True, 0.05, True, metrics
    )
    assert dec_fwd.state == 'OBSTACLE_STOP'
    assert dec_fwd.vx == 0.0

    dec_back = arbiter.evaluate(
        -0.18, 0.0, 0.0, 0.5, False, 0.02, True, 0.05, True, metrics
    )
    assert dec_back.state == 'NORMAL'
    assert math.isclose(dec_back.vx, -0.18, abs_tol=1e-6)


def test_front_stop_allows_lateral_dodge_and_narrow_gate_spin():
    cfg = _make_cfg()
    arbiter = SafetyArbiterLogic(cfg)

    # Front obstacle at 0.36m blocks vx>0, but lateral dodge (vy=0.18) and yaw (wz=0.45) remain active
    metrics = ScanMetrics(front_min_m=0.36, rear_min_m=2.0, left_min_m=1.5, right_min_m=1.5, omni_min_m=0.36)
    dec = arbiter.evaluate(
        0.25, 0.18, 0.45, 0.5, False, 0.02, True, 0.05, True, metrics
    )
    assert dec.state == 'OBSTACLE_STOP'
    assert dec.vx == 0.0
    assert math.isclose(dec.vy, 0.18, abs_tol=1e-6)
    assert math.isclose(dec.wz, 0.45, abs_tol=1e-6)

    # Inside 0.85m gate (side walls at 0.41m): turning/idling (vx=0, vy=0) must NOT latch OBSTACLE_STOP
    gate_metrics = ScanMetrics(front_min_m=1.8, rear_min_m=1.8, left_min_m=0.41, right_min_m=0.41, omni_min_m=0.41)
    dec_turn = arbiter.evaluate(
        0.0, 0.0, 0.35, 0.5, False, 0.02, True, 0.05, True, gate_metrics
    )
    assert dec_turn.state == 'NORMAL'
    assert math.isclose(dec_turn.wz, 0.35, abs_tol=1e-6)

    # Even if omni_min < 0.22m on front-left, clear right lateral evasion (vy<0) remains allowed
    close_metrics = ScanMetrics(front_min_m=0.20, rear_min_m=2.0, left_min_m=0.20, right_min_m=1.5, omni_min_m=0.20)
    dec_dodge = arbiter.evaluate(
        0.10, -0.18, 0.40, 0.5, False, 0.02, True, 0.05, True, close_metrics
    )
    assert dec_dodge.state == 'OBSTACLE_STOP'
    assert dec_dodge.vx == 0.0
    assert math.isclose(dec_dodge.vy, -0.18, abs_tol=1e-6)
    assert math.isclose(dec_dodge.wz, 0.40, abs_tol=1e-6)


def test_dynamic_obstacle_predictive_evasion_sidesteps_crossing_threat():
    cfg = _make_cfg()
    arbiter = SafetyArbiterLogic(cfg)
    metrics = ScanMetrics(front_min_m=1.1, rear_min_m=2.0, left_min_m=2.0, right_min_m=2.0, omni_min_m=1.1)

    # 1) When Nav2 command is already safe (obstacle far away or diverging), evasion returns None
    safe_obs = [DynamicObstacleState(obs_id=1, x=1.2, y=0.8, vx=0.0, vy=0.55, radius=0.25, is_moving=True)]
    assert compute_dynamic_evasion_cmd((0.0, 0.0, 0.0), 'odom', safe_obs, metrics, cfg, cmd_vel=(0.35, 0.0)) is None

    # 2) Moving obstacle at (0.85, 0.25) crossing downward (vx=0, vy=-0.55) across robot forward path
    obs = [DynamicObstacleState(obs_id=1, x=0.85, y=0.25, vx=0.0, vy=-0.55, radius=0.25, is_moving=True)]
    ev = compute_dynamic_evasion_cmd((0.0, 0.0, 0.0), 'odom', obs, metrics, cfg, cmd_vel=(0.35, 0.0))
    assert ev is not None
    ev_vx, ev_vy, ttc = ev
    assert ttc <= cfg.evade_horizon_sec
    assert math.hypot(ev_vx, ev_vy) > 0.1

    dec = arbiter.evaluate(
        0.30, 0.0, 0.0, 0.5, False, 0.02, True, 0.05, True, metrics, evasion_cmd=ev
    )
    assert 'DYNAMIC_EVASION' in dec.reason
    assert math.hypot(dec.vx, dec.vy) > 0.1

    # 3) Multi-obstacle check: if obs1 threatens front-left and obs2 blocks right, pick backward (-vx) not right
    multi_obs = [
        DynamicObstacleState(obs_id=1, x=0.65, y=0.25, vx=0.0, vy=-0.50, radius=0.25, is_moving=True),
        DynamicObstacleState(obs_id=2, x=0.20, y=-0.60, vx=0.0, vy=0.35, radius=0.25, is_moving=True),
    ]
    ev_multi = compute_dynamic_evasion_cmd((0.0, 0.0, 0.0), 'odom', multi_obs, metrics, cfg, cmd_vel=(0.35, 0.0))
    assert ev_multi is not None
    assert ev_multi[0] < 0.0  # steps backward rather than dodging into obs2 on the right


def test_narrow_passage_side_walls_do_not_trigger_forward_stop():
    cfg = _make_cfg()
    arbiter = SafetyArbiterLogic(cfg)
    # 0.85m passage => side walls at 0.425m (> omni_stop 0.28m), front clear 3.0m
    ranges = [3.0] * 360
    ranges[90] = 0.425
    ranges[270] = 0.425
    metrics = compute_scan_metrics(
        ranges, -math.pi, 2.0 * math.pi / 360.0, 0.15, 15.0, cfg
    )
    dec = arbiter.evaluate(
        0.30, 0.0, 0.0, 0.5, False, 0.02, True, 0.05, True, metrics
    )
    assert dec.state == 'NORMAL'
    assert math.isclose(dec.vx, 0.30, abs_tol=1e-6)


def test_estop_and_accel_clamp():
    cfg = _make_cfg()
    arbiter = SafetyArbiterLogic(cfg)
    metrics = ScanMetrics(front_min_m=3.0, omni_min_m=3.0)

    # First step with dt=0.02 limits vx jump to max_accel_vx * dt = 0.03
    dec = arbiter.evaluate(
        1.0, 0.0, 0.0, 0.02, False, 0.01, True, 0.05, True, metrics
    )
    assert math.isclose(dec.vx, 0.03, abs_tol=1e-6)

    # E-stop locks output to 0 immediately
    dec_estop = arbiter.evaluate(
        0.30, 0.10, 0.40, 0.02, True, 0.01, True, 0.05, True, metrics
    )
    assert dec_estop.state == 'ESTOP'
    assert (dec_estop.vx, dec_estop.vy, dec_estop.wz) == (0.0, 0.0, 0.0)


def test_primary_monitored_topic_latches_against_fallback_loop():
    # Before primary (/cmd_vel_monitored) has ever published, fallback (/cmd_vel_nav) is allowed
    assert select_cmd_source(
        has_primary=False, primary_age=999.0,
        has_fallback=True, fallback_age=0.05,
        enable_fallback=True, latch_primary_once_seen=True,
        fallback_switch_timeout=0.60, cmd_timeout=0.50,
    ) is True

    # Once primary (/cmd_vel_monitored) has been seen, never fall back even if primary pauses
    assert select_cmd_source(
        has_primary=True, primary_age=1.20,
        has_fallback=True, fallback_age=0.05,
        enable_fallback=True, latch_primary_once_seen=True,
        fallback_switch_timeout=0.60, cmd_timeout=0.50,
    ) is False
