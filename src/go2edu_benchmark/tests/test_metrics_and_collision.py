"""Unit tests for go2edu_benchmark collision geometry, metrics math, and scenario config sanity."""

import csv
import json
import math
import os
import sys

import pytest

PKG_ROOT = os.path.normpath(os.path.join(os.path.dirname(__file__), '..'))
if PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)

from go2edu_benchmark.collision_checker import (  # noqa: E402
    BoxObstacle,
    CollisionEpisodeTracker,
    CylinderObstacle,
    RobotFootprint,
    WorldBounds,
    WorldCollisionModel,
    load_dynamic_obstacle_shapes,
    load_world_collision_model,
    obb_vs_bounds_clearance,
    obb_vs_circle_clearance,
    obb_vs_obb_clearance,
    poses_to_dynamic_obstacles,
)
from go2edu_benchmark.metrics import (  # noqa: E402
    MotionSample,
    ObstacleTimingSample,
    PoseSample,
    TrialMetrics,
    categorize_pauses,
    compute_cross_track_error,
    compute_filtered_motion_smoothness,
    compute_localization_metrics,
    compute_motion_smoothness,
    compute_obstacle_response_latency_ms,
    compute_path_length,
    detect_non_safety_pauses,
    evaluate_trial_acceptance,
    load_acceptance_thresholds,
    parse_vmrss_kb,
    summarize_trials,
    write_results_csv,
    write_results_json,
)
from go2edu_benchmark.runner import load_scenarios_config  # noqa: E402

WS_DIR = os.path.normpath(os.path.join(PKG_ROOT, '..', '..'))
WORLD_BOUNDS_YAML = os.path.join(WS_DIR, 'src', 'go2edu_gazebo', 'config', 'world_bounds.yaml')
DYN_OBS_YAML = os.path.join(WS_DIR, 'src', 'go2edu_gazebo', 'config', 'dynamic_obstacles.yaml')
SCENARIOS_YAML = os.path.join(PKG_ROOT, 'config', 'scenarios.yaml')
THRESHOLDS_YAML = os.path.join(PKG_ROOT, 'config', 'acceptance_thresholds.yaml')
SAFETY_YAML = os.path.join(WS_DIR, 'src', 'go2edu_safety', 'config', 'safety_arbiter.yaml')


def test_obb_vs_obb_clearance_and_overlap():
    # Separated along X: robot half_x=0.36 at x=0, box half_x=0.5 at x=1.5 -> gap = 1.5 - 0.5 - 0.36 = 0.64
    clr = obb_vs_obb_clearance(0.0, 0.0, 0.36, 0.20, 0.0, 1.5, 0.0, 0.5, 0.5, 0.0)
    assert math.isclose(clr, 0.64, abs_tol=1e-6)

    # Overlapping when rotated 90 deg
    ov = obb_vs_obb_clearance(0.0, 0.0, 0.36, 0.20, math.pi / 2.0, 0.0, 0.45, 0.3, 0.2, 0.0)
    assert ov <= 0.0


def test_obb_vs_circle_clearance_and_overlap():
    # Circle directly ahead along +X: center at (1.0, 0.0), r=0.25 -> 1.0 - 0.36 - 0.25 = 0.39
    clr = obb_vs_circle_clearance(0.0, 0.0, 0.36, 0.20, 0.0, 1.0, 0.0, 0.25)
    assert math.isclose(clr, 0.39, abs_tol=1e-6)

    # Circle touching corner region diagonally
    clr_hit = obb_vs_circle_clearance(0.0, 0.0, 0.36, 0.20, 0.0, 0.45, 0.30, 0.20)
    assert clr_hit < 0.0


def test_obb_vs_bounds_clearance():
    bounds = WorldBounds(xmin=-6.0, xmax=6.0, ymin=-5.0, ymax=5.0)
    assert obb_vs_bounds_clearance(0.0, 0.0, 0.36, 0.20, 0.0, bounds) > 4.0
    # Corner protrudes past xmax=6.0 when x=5.75, yaw=0
    assert obb_vs_bounds_clearance(5.75, 0.0, 0.36, 0.20, 0.0, bounds) < 0.0


def test_world_model_and_episode_tracker():
    model = WorldCollisionModel(
        bounds=WorldBounds(-5.0, 5.0, -5.0, 5.0),
        static_boxes=[BoxObstacle('crate', 2.0, 0.0, 0.8, 0.8, 0.0)],
        static_cylinders=[CylinderObstacle('pillar', -2.0, 0.0, 0.35)],
        robot=RobotFootprint(0.36, 0.20, 0.0),
    )
    tracker = CollisionEpisodeTracker()
    # Episode 1: clear -> hit -> hit -> clear
    tracker.update(model.check_pose(0.0, 0.0, 0.0))
    tracker.update(model.check_pose(1.5, 0.0, 0.0))
    tracker.update(model.check_pose(1.6, 0.0, 0.0))
    tracker.update(model.check_pose(0.0, 0.0, 0.0))
    # Episode 2: hit pillar
    tracker.update(model.check_pose(-1.5, 0.0, 0.0))

    assert tracker.episode_count == 2
    assert tracker.colliding_samples == 3
    assert set(tracker.obstacles_hit) == {'crate', 'pillar'}
    assert tracker.min_clearance_m < 0.0


def test_all_scenario_waypoints_collision_free():
    cfg = load_scenarios_config(SCENARIOS_YAML)
    for skey, scfg in cfg['scenarios'].items():
        runs = [scfg]
        if 'sub_runs' in scfg:
            for sub in scfg['sub_runs'].values():
                merged = dict(scfg)
                merged.update(sub)
                runs.append(merged)
        for run in runs:
            model = load_world_collision_model(WORLD_BOUNDS_YAML, run['world'], RobotFootprint(0.36, 0.20, 0.02))
            sp = run['spawn']
            sp_res = model.check_pose(sp['x'], sp['y'], sp.get('yaw', 0.0))
            assert not sp_res.colliding, f"Scenario {skey} spawn collides: {sp_res.colliding_obstacles}"
            for g in run.get('goals', []):
                g_res = model.check_pose(g['x'], g['y'], g.get('yaw', 0.0))
                assert not g_res.colliding, (
                    f"Scenario {skey} goal {g['name']} collides with {g_res.colliding_obstacles}"
                )


def test_dynamic_obstacle_pose_conversion():
    specs = load_dynamic_obstacle_shapes(DYN_OBS_YAML)
    assert len(specs) == 4
    poses = [(2.5, 0.0, 0.0), (3.3, -1.8, 0.0), (-2.0, 2.5, 0.0), (3.0, 1.5, 0.0)]
    boxes, cyls = poses_to_dynamic_obstacles(specs, poses)
    assert len(boxes) == 2
    assert len(cyls) == 2


def test_path_length_and_localization_metrics():
    pts = [(0.0, 0.0), (3.0, 0.0), (3.0, 4.0)]
    assert math.isclose(compute_path_length(pts), 7.0, abs_tol=1e-9)

    gt = [
        PoseSample(0.0, 0.0, 0.0, 0.0),
        PoseSample(1.0, 1.0, 0.0, math.pi - 0.05),
    ]
    est = [
        PoseSample(0.01, 0.03, 0.04, 0.0),
        PoseSample(1.01, 1.00, 0.00, -math.pi + 0.05),
    ]
    loc = compute_localization_metrics(gt, est)
    assert loc['matched_samples'] == 2
    # Errors: 0.05m and 0.0m -> RMSE = sqrt(0.0025 / 2) = 0.035355
    assert math.isclose(loc['pos_rmse_m'], math.sqrt(0.0025 / 2.0), abs_tol=1e-5)
    assert math.isclose(loc['yaw_max_rad'], 0.10, abs_tol=1e-5)


def test_detect_non_safety_pauses_ignores_safety_stop():
    samples = []
    t = 0.0
    # 0.0..0.5s: moving
    for _ in range(5):
        samples.append(MotionSample(t, 0.3, 0.0, 0.0, safety_state='NORMAL', nav_active=True))
        t += 0.1
    # 0.5..1.0s: 0.5s pause in NORMAL -> counts as 1 pause
    for _ in range(5):
        samples.append(MotionSample(t, 0.0, 0.0, 0.0, safety_state='NORMAL', nav_active=True))
        t += 0.1
    # 1.0..1.4s: moving
    for _ in range(4):
        samples.append(MotionSample(t, 0.3, 0.0, 0.0, safety_state='NORMAL', nav_active=True))
        t += 0.1
    # 1.4..2.0s: stopped by safety STOP -> must NOT count as non-safety pause
    for _ in range(6):
        samples.append(MotionSample(t, 0.0, 0.0, 0.0, safety_state='STOP', nav_active=True))
        t += 0.1

    cnt, dur = detect_non_safety_pauses(samples, moving_speed_eps=0.05, min_pause_sec=0.25)
    assert cnt == 1
    assert math.isclose(dur, 0.5, abs_tol=1e-6)


def test_compute_motion_smoothness_and_latency():
    # Constant accel a = 0.4 m/s^2 -> zero jerk
    samples = [MotionSample(t * 0.1, 0.4 * (t * 0.1), 0.0, 0.0) for t in range(11)]
    sm = compute_motion_smoothness(samples)
    assert math.isclose(sm['max_speed_mps'], 0.4, abs_tol=1e-6)
    assert math.isclose(sm['mean_accel_mps2'], 0.4, abs_tol=1e-5)
    assert math.isclose(sm['rms_jerk_mps3'], 0.0, abs_tol=1e-5)

    timing = [
        ObstacleTimingSample(0.8, 3.0, 3.0, 0.3, 0.0, 0.0, 0.3, 0.0, 0.0),
        ObstacleTimingSample(0.9, 2.2, 2.2, 0.3, 0.0, 0.0, 0.3, 0.0, 0.0),
        ObstacleTimingSample(1.0, 1.5, 1.5, 0.3, 0.0, 0.0, 0.3, 0.0, 0.0),  # onset
        ObstacleTimingSample(1.06, 1.45, 1.45, 0.3, 0.0, 0.0, 0.3, 0.0, 0.0),
        ObstacleTimingSample(1.12, 1.40, 1.40, 0.15, 0.1, 0.2, 0.15, 0.1, 0.2),  # response
    ]
    lat = compute_obstacle_response_latency_ms(timing, dist_trigger_m=1.80)
    assert lat is not None
    assert math.isclose(lat, 120.0, abs_tol=1e-4)


def test_proc_rss_and_export(tmp_path):
    rss = parse_vmrss_kb('Name:\tgzserver\nVmRSS:\t  204800 kB\n')
    assert rss == 204800.0

    t1 = TrialMetrics(
        scenario='A',
        trial_index=1,
        world='world_01_empty_room',
        planner='smac2d',
        controller='mppi_omni',
        localization_mode='amcl',
        pipeline='optimized',
        sim_mode='quadruped',
        nav_success=True,
        nav_status='SUCCEEDED',
        elapsed_sec=25.0,
        ground_truth_collision_count=0,
        collision_samples=0,
        min_clearance_m=0.85,
        planned_path_length_m=8.0,
        actual_path_length_m=8.3,
        path_efficiency_ratio=1.0375,
        rms_jerk_mps3=0.45,
        cpu_percent_mean=42.0,
        rss_memory_mb_max=650.0,
    )
    summary = summarize_trials([t1])
    assert summary['num_trials'] == 1

    jpath = write_results_json(str(tmp_path / 'out.json'), [t1], {'run': 'unit'})
    cpath = write_results_csv(str(tmp_path / 'out.csv'), [t1])
    assert json.loads(open(jpath, encoding='utf-8').read())['summary']['num_trials'] == 1
    rows = list(csv.DictReader(open(cpath, encoding='utf-8')))
    assert len(rows) == 1
    assert rows[0]['scenario'] == 'A'


def _valid_fault_trial(lidar_sec: float = 0.36) -> TrialMetrics:
    return TrialMetrics(
        scenario='E',
        trial_index=1,
        world='world_01_empty_room',
        planner='smac2d',
        controller='mppi_omni',
        localization_mode='amcl',
        pipeline='optimized',
        sim_mode='quadruped',
        nav_success=True,
        nav_status='FAULT_INJECTION_PASS',
        elapsed_sec=12.0,
        ground_truth_collision_count=0,
        collision_samples=0,
        min_clearance_m=1.20,
        extra={
            'sample_counts': {'gt_poses': 100, 'scans': 30, 'cmd_final': 100, 'safety_msgs': 30, 'est_poses': 20, 'dyn_obs_gt': 0},
            'lidar_fault_pids_count': 1,
            'lidar_timeout_final_cmd_sec': lidar_sec,
            'lidar_scan_gap_sec': 0.45,
            'lidar_recovered': True,
            'estop_service_ok': True,
            'estop_final_cmd_sec': 0.005,
            'estop_nonzero_reappeared': False,
            'estop_recovered': True,
            'loc_anomaly_peak_err_m': 4.1,
            'loc_action_taken': 'reinit_initialpose_from_gt',
            'loc_recovery_elapsed_sec': 0.65,
            'loc_recovery_stable_hold': True,
        },
    )


def test_unified_thresholds_and_boundary_05034_fails():
    import yaml as _yaml

    th = load_acceptance_thresholds(THRESHOLDS_YAML)
    sc = load_scenarios_config(SCENARIOS_YAML)
    sf = _yaml.safe_load(open(SAFETY_YAML, encoding='utf-8'))['safety_arbiter_node']['ros__parameters']
    assert th['lidar_timeout_final_cmd_max_sec'] == 0.50
    assert sc['scenarios']['E']['faults']['lidar_timeout_limit_sec'] == 0.50
    assert sf['sensor_timeout_sec'] < th['lidar_timeout_final_cmd_max_sec']

    # Boundary regression: 0.5034 s from baseline review MUST FAIL against <= 0.50 s
    v_fail = evaluate_trial_acceptance(_valid_fault_trial(0.5034), thresholds=th)
    assert v_fail['data_sufficient'] is True
    assert v_fail['safe_stop_pass'] is False
    assert v_fail['overall_pass'] is False

    # 0.499 s passes
    v_pass = evaluate_trial_acceptance(_valid_fault_trial(0.499), thresholds=th)
    assert v_pass['safe_stop_pass'] is True
    assert v_pass['overall_pass'] is True


def test_acceptance_rejects_missing_data_overlap_and_bad_localization_recovery():
    th = load_acceptance_thresholds(THRESHOLDS_YAML)

    # 1) Dynamic goal reached WITH geometric overlap MUST FAIL
    dyn_overlap = TrialMetrics(
        scenario='C',
        trial_index=1,
        world='world_05_dynamic_obstacles',
        planner='smac2d',
        controller='mppi_omni',
        localization_mode='amcl',
        pipeline='optimized',
        sim_mode='quadruped',
        nav_success=True,
        nav_status='SUCCEEDED',
        elapsed_sec=60.0,
        ground_truth_collision_count=1,
        collision_samples=5,
        min_clearance_m=-0.12,
        dynamic_avoidance_success=False,
        extra={
            'sample_counts': {'gt_poses': 100, 'scans': 30, 'cmd_final': 100, 'safety_msgs': 30, 'est_poses': 20, 'dyn_obs_gt': 50},
            'sudden_intrusion_injected': True,
            'sudden_intrusion_verified': True,
        },
    )
    vd = evaluate_trial_acceptance(dyn_overlap, thresholds=th)
    assert vd['goal_reached'] is True
    assert vd['zero_geometric_overlap'] is False
    assert vd['dynamic_avoidance_pass'] is False
    assert vd['overall_pass'] is False

    # 2) Missing cmd_final/scans/dyn_obs_gt MUST fail data_sufficient and overall_pass
    missing = _valid_fault_trial(0.35)
    missing.extra['sample_counts']['cmd_final'] = 0
    missing.extra['sample_counts']['scans'] = 0
    vm = evaluate_trial_acceptance(missing, thresholds=th)
    assert vm['data_sufficient'] is False
    assert 'cmd_final' in vm['missing_fields']
    assert 'scans' in vm['missing_fields']
    assert vm['overall_pass'] is False

    # 3) Zero collisions during Scenario E is NOT enough if localization did not actually recover stably
    bad_loc = _valid_fault_trial(0.35)
    bad_loc.extra['loc_recovery_stable_hold'] = False
    vl = evaluate_trial_acceptance(bad_loc, thresholds=th)
    assert vl['zero_geometric_overlap'] is True
    assert vl['localization_recovery_pass'] is False
    assert vl['overall_pass'] is False


def test_filtered_smoothness_cte_and_pause_categorization():
    # 50 Hz signal with slow ramp + 4 Hz quadruped gait oscillation
    samples = []
    for k in range(150):
        t = k * 0.02
        gait = 0.06 * math.sin(2.0 * math.pi * 4.0 * t)
        samples.append(MotionSample(t_sec=t, vx=0.25 + gait, vy=0.0, wz=0.0, cmd_vx=0.25, cmd_vy=0.0, cmd_wz=0.0))
    raw = compute_motion_smoothness(samples)
    filt = compute_filtered_motion_smoothness(samples, cutoff_hz=1.8)
    assert filt['filt_rms_jerk_mps3'] < raw['rms_jerk_mps3'] * 0.25
    assert filt['cmd_rms_jerk_mps3'] < 1e-6

    cte = compute_cross_track_error(
        [PoseSample(0.0, 1.0, 0.2, 0.0), PoseSample(1.0, 2.0, -0.4, 0.0)],
        [(0.0, 0.0), (3.0, 0.0)],
    )
    assert math.isclose(cte['cte_mean_m'], 0.3, abs_tol=1e-6)
    assert math.isclose(cte['cte_max_m'], 0.4, abs_tol=1e-6)

    p_samples = [
        MotionSample(0.0, 0.0, 0.0, 0.0, safety_state='OBSTACLE_STOP', nav_active=True),
        MotionSample(0.35, 0.0, 0.0, 0.0, safety_state='OBSTACLE_STOP', nav_active=True),
        MotionSample(0.40, 0.0, 0.0, 0.0, safety_state='SLOWDOWN', nav_active=True),
        MotionSample(0.75, 0.0, 0.0, 0.0, safety_state='SLOWDOWN', nav_active=True),
        MotionSample(0.80, 0.0, 0.0, 0.0, safety_state='NORMAL', nav_active=True),
        MotionSample(1.15, 0.0, 0.0, 0.0, safety_state='NORMAL', nav_active=True),
    ]
    cats = categorize_pauses(p_samples)
    assert cats['safety_stop_pause_count'] == 1
    assert cats['obstacle_yield_pause_count'] == 1
    assert cats['control_jitter_pause_count'] == 1
