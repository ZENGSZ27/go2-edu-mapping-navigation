"""Benchmark metric computation, Linux /proc RSS/CPU sampling, and JSON/CSV export."""

from __future__ import annotations

import csv
from dataclasses import asdict, dataclass, field
import json
import math
import os
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

import yaml


@dataclass(frozen=True)
class PoseSample:
    t_sec: float
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class MotionSample:
    t_sec: float
    vx: float
    vy: float
    wz: float
    cmd_vx: float = 0.0
    cmd_vy: float = 0.0
    cmd_wz: float = 0.0
    safety_state: str = 'NORMAL'
    nav_active: bool = True


@dataclass(frozen=True)
class ObstacleTimingSample:
    t_sec: float
    min_scan_range_m: float
    dyn_obs_dist_m: float
    cmd_nav_vx: float
    cmd_nav_vy: float
    cmd_nav_wz: float
    cmd_safe_vx: float
    cmd_safe_vy: float
    cmd_safe_wz: float


@dataclass
class TrialMetrics:
    scenario: str
    trial_index: int
    world: str
    planner: str
    controller: str
    localization_mode: str
    pipeline: str
    sim_mode: str
    nav_success: bool
    nav_status: str
    elapsed_sec: float
    ground_truth_collision_count: int
    collision_samples: int
    min_clearance_m: float
    colliding_obstacles: List[str] = field(default_factory=list)
    planned_path_length_m: float = 0.0
    actual_path_length_m: float = 0.0
    path_efficiency_ratio: float = 0.0
    localization_pos_rmse_m: float = 0.0
    localization_pos_mean_m: float = 0.0
    localization_pos_max_m: float = 0.0
    localization_yaw_rmse_rad: float = 0.0
    non_safety_pause_count: int = 0
    total_pause_sec: float = 0.0
    diag_pause_count: int = 0
    diag_pause_sec: float = 0.0
    mean_speed_mps: float = 0.0
    max_speed_mps: float = 0.0
    mean_accel_mps2: float = 0.0
    max_accel_mps2: float = 0.0
    rms_jerk_mps3: float = 0.0
    peak_jerk_mps3: float = 0.0
    rms_angular_jerk_rps3: float = 0.0
    obstacle_to_cmd_latency_ms: Optional[float] = None
    pipeline_latency_ms: Optional[float] = None
    dynamic_avoidance_success: Optional[bool] = None
    cpu_percent_mean: Optional[float] = None
    cpu_percent_max: Optional[float] = None
    rss_memory_mb_mean: Optional[float] = None
    rss_memory_mb_max: Optional[float] = None
    overall_pass: bool = False
    verdicts: Dict[str, Any] = field(default_factory=dict)
    extra: Dict[str, Any] = field(default_factory=dict)


def default_thresholds_yaml_path() -> str:
    """Resolve acceptance_thresholds.yaml from package share or source tree."""
    try:
        from ament_index_python.packages import get_package_share_directory
        candidate = os.path.join(
            get_package_share_directory('go2edu_benchmark'),
            'config',
            'acceptance_thresholds.yaml',
        )
        if os.path.isfile(candidate):
            return candidate
    except Exception:
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.normpath(os.path.join(here, '..', 'config', 'acceptance_thresholds.yaml'))


def load_acceptance_thresholds(yaml_path: Optional[str] = None) -> Dict[str, Any]:
    path = yaml_path or default_thresholds_yaml_path()
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    if 'thresholds' in data and isinstance(data['thresholds'], dict):
        out = dict(data['thresholds'])
    else:
        out = dict(data)
    out['_source_path'] = path
    return out


def first_sustained_below(
    events: Sequence[Tuple[float, float]],
    threshold: float,
    min_samples: int = 3,
    hold_sec: float = 0.20,
    t0: float = 0.0,
) -> Optional[float]:
    """Return elapsed seconds from t0 until value stays <= threshold for >= min_samples and >= hold_sec."""
    run: List[float] = []
    for t, val in events:
        if t < t0:
            continue
        if val <= threshold:
            run.append(t)
            if len(run) >= min_samples and (run[-1] - run[0]) >= hold_sec:
                return run[0] - t0
        else:
            run.clear()
    return None


def _zero_phase_lowpass(series: Sequence[Tuple[float, float]], cutoff_hz: float = 1.8) -> List[float]:
    """Zero-phase forward-backward exponential low-pass filter on non-uniform time series.

    Removes high-frequency (~4 Hz) quadruped gait bounce without phase shift while
    preserving trajectory changes below cutoff_hz.
    """
    n = len(series)
    if n == 0:
        return []
    if n == 1 or cutoff_hz <= 0.0:
        return [v for _, v in series]

    tau = 1.0 / (2.0 * math.pi * cutoff_hz)
    fwd = [series[0][1]] * n
    for i in range(1, n):
        dt = max(1e-4, min(0.25, series[i][0] - series[i - 1][0]))
        alpha = dt / (tau + dt)
        fwd[i] = fwd[i - 1] + alpha * (series[i][1] - fwd[i - 1])

    bwd = [fwd[-1]] * n
    for i in range(n - 2, -1, -1):
        dt = max(1e-4, min(0.25, series[i + 1][0] - series[i][0]))
        alpha = dt / (tau + dt)
        bwd[i] = bwd[i + 1] + alpha * (fwd[i] - bwd[i + 1])
    return bwd


def _point_to_segment_dist(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    vx, vy = bx - ax, by - ay
    d2 = vx * vx + vy * vy
    if d2 <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / d2))
    return math.hypot(px - (ax + t * vx), py - (ay + t * vy))


def compute_cross_track_error(
    gt_poses: Sequence[PoseSample],
    plan_points: Sequence[Tuple[float, float]],
) -> Dict[str, float]:
    """Compute mean and max cross-track error (m) of robot trajectory vs planned path."""
    if not gt_poses or len(plan_points) < 2:
        return {'cte_mean_m': 0.0, 'cte_max_m': 0.0, 'samples': 0}
    errs = []
    for p in gt_poses:
        dmin = min(
            _point_to_segment_dist(
                p.x, p.y, plan_points[i][0], plan_points[i][1], plan_points[i + 1][0], plan_points[i + 1][1]
            )
            for i in range(len(plan_points) - 1)
        )
        errs.append(dmin)
    return {
        'cte_mean_m': sum(errs) / float(len(errs)),
        'cte_max_m': max(errs),
        'samples': len(errs),
    }


def categorize_pauses(
    samples: Sequence[MotionSample],
    moving_speed_eps: float = 0.05,
    min_pause_sec: float = 0.25,
) -> Dict[str, Any]:
    """Classify low-speed intervals into safety_stop, obstacle_yield, and control_jitter pauses."""
    ordered = sorted(samples, key=lambda s: s.t_sec)
    cats = {
        'safety_stop': {'count': 0, 'sec': 0.0},
        'obstacle_yield': {'count': 0, 'sec': 0.0},
        'control_jitter': {'count': 0, 'sec': 0.0},
    }
    if len(ordered) < 2:
        return {
            'safety_stop_pause_count': 0,
            'safety_stop_pause_sec': 0.0,
            'obstacle_yield_pause_count': 0,
            'obstacle_yield_pause_sec': 0.0,
            'control_jitter_pause_count': 0,
            'control_jitter_pause_sec': 0.0,
        }

    cur_cat: Optional[str] = None
    cur_dur = 0.0
    counted = False
    for i in range(1, len(ordered)):
        prev = ordered[i - 1]
        curr = ordered[i]
        dt = curr.t_sec - prev.t_sec
        if dt <= 0.0 or dt > 1.0 or not curr.nav_active:
            cur_cat, cur_dur, counted = None, 0.0, False
            continue
        spd = math.hypot(curr.vx, curr.vy)
        if spd >= moving_speed_eps:
            cur_cat, cur_dur, counted = None, 0.0, False
            continue
        st = curr.safety_state.upper()
        if st in ('ESTOP', 'SENSOR_TIMEOUT', 'OBSTACLE_STOP', 'CMD_TIMEOUT', 'STOP'):
            cat = 'safety_stop'
        elif st == 'SLOWDOWN':
            cat = 'obstacle_yield'
        else:
            cat = 'control_jitter'
        if cat != cur_cat:
            cur_cat = cat
            cur_dur = dt
            counted = False
        else:
            cur_dur += dt
        if cur_dur >= min_pause_sec:
            if not counted:
                cats[cat]['count'] += 1
                cats[cat]['sec'] += cur_dur
                counted = True
            else:
                cats[cat]['sec'] += dt

    return {
        'safety_stop_pause_count': cats['safety_stop']['count'],
        'safety_stop_pause_sec': round(cats['safety_stop']['sec'], 3),
        'obstacle_yield_pause_count': cats['obstacle_yield']['count'],
        'obstacle_yield_pause_sec': round(cats['obstacle_yield']['sec'], 3),
        'control_jitter_pause_count': cats['control_jitter']['count'],
        'control_jitter_pause_sec': round(cats['control_jitter']['sec'], 3),
    }


def compute_filtered_motion_smoothness(
    samples: Sequence[MotionSample],
    cutoff_hz: float = 1.8,
    min_dt_sec: float = 1e-3,
    max_dt_sec: float = 0.5,
) -> Dict[str, float]:
    """Compute filtered trajectory smoothness (excluding ~4Hz gait ripple) and cmd stream jerk."""
    if len(samples) < 3:
        return {
            'filt_mean_accel_mps2': 0.0,
            'filt_max_accel_mps2': 0.0,
            'filt_rms_jerk_mps3': 0.0,
            'filt_peak_jerk_mps3': 0.0,
            'filt_rms_angular_jerk_rps3': 0.0,
            'cmd_rms_jerk_mps3': 0.0,
            'cmd_peak_jerk_mps3': 0.0,
            'cmd_rms_angular_jerk_rps3': 0.0,
            'sample_rate_hz': 0.0,
            'filter_cutoff_hz': cutoff_hz,
        }

    ordered = sorted(samples, key=lambda s: s.t_sec)
    dts = [ordered[i].t_sec - ordered[i - 1].t_sec for i in range(1, len(ordered)) if min_dt_sec < (ordered[i].t_sec - ordered[i - 1].t_sec) <= max_dt_sec]
    mean_dt = (sum(dts) / len(dts)) if dts else 0.02
    sample_rate = 1.0 / max(1e-4, mean_dt)

    vx_f = _zero_phase_lowpass([(s.t_sec, s.vx) for s in ordered], cutoff_hz)
    vy_f = _zero_phase_lowpass([(s.t_sec, s.vy) for s in ordered], cutoff_hz)
    wz_f = _zero_phase_lowpass([(s.t_sec, s.wz) for s in ordered], cutoff_hz)

    filt_samples = [
        MotionSample(
            t_sec=ordered[i].t_sec,
            vx=vx_f[i],
            vy=vy_f[i],
            wz=wz_f[i],
        )
        for i in range(len(ordered))
    ]
    filt_stats = compute_motion_smoothness(filt_samples, min_dt_sec=min_dt_sec, max_dt_sec=max_dt_sec)

    cmd_samples = [
        MotionSample(
            t_sec=s.t_sec,
            vx=s.cmd_vx,
            vy=s.cmd_vy,
            wz=s.cmd_wz,
        )
        for s in ordered
    ]
    cmd_stats = compute_motion_smoothness(cmd_samples, min_dt_sec=min_dt_sec, max_dt_sec=max_dt_sec)

    return {
        'filt_mean_accel_mps2': round(filt_stats['mean_accel_mps2'], 4),
        'filt_max_accel_mps2': round(filt_stats['max_accel_mps2'], 4),
        'filt_rms_jerk_mps3': round(filt_stats['rms_jerk_mps3'], 4),
        'filt_peak_jerk_mps3': round(filt_stats['peak_jerk_mps3'], 4),
        'filt_rms_angular_jerk_rps3': round(filt_stats['rms_angular_jerk_rps3'], 4),
        'cmd_rms_jerk_mps3': round(cmd_stats['rms_jerk_mps3'], 4),
        'cmd_peak_jerk_mps3': round(cmd_stats['peak_jerk_mps3'], 4),
        'cmd_rms_angular_jerk_rps3': round(cmd_stats['rms_angular_jerk_rps3'], 4),
        'sample_rate_hz': round(sample_rate, 2),
        'filter_cutoff_hz': cutoff_hz,
    }


def evaluate_trial_acceptance(
    trial: Union[TrialMetrics, Dict[str, Any]],
    thresholds: Optional[Dict[str, Any]] = None,
    dynamic_expected: Optional[bool] = None,
    fault_expected: Optional[bool] = None,
    intrusion_expected: Optional[bool] = None,
) -> Dict[str, Any]:
    """Evaluate strict, independent acceptance verdicts from trial metrics and raw sample completeness."""
    th = thresholds if thresholds is not None else load_acceptance_thresholds()
    td = asdict(trial) if isinstance(trial, TrialMetrics) else dict(trial)
    extra = td.get('extra') or {}
    counts = extra.get('sample_counts') or {}
    scenario_upper = str(td.get('scenario', '')).upper()

    is_fault = fault_expected if fault_expected is not None else (
        scenario_upper.startswith('E') or str(td.get('nav_status', '')).startswith('FAULT_INJECTION')
    )
    is_dynamic = dynamic_expected if dynamic_expected is not None else (
        td.get('dynamic_avoidance_success') is not None or scenario_upper.startswith('C')
    )
    is_intrusion = intrusion_expected if intrusion_expected is not None else (
        scenario_upper == 'C' or bool(extra.get('sudden_intrusion_expected', False))
    )

    missing_fields: List[str] = []
    if int(counts.get('gt_poses', 0)) < int(th.get('min_gt_samples', 20)):
        missing_fields.append('gt_poses')
    if int(counts.get('scans', 0)) < int(th.get('min_scan_samples', 5)):
        missing_fields.append('scans')
    if int(counts.get('cmd_final', 0)) < int(th.get('min_cmd_final_samples', 20)):
        missing_fields.append('cmd_final')
    if int(counts.get('safety_msgs', 0)) < int(th.get('min_safety_samples', 5)):
        missing_fields.append('safety_msgs')
    if int(counts.get('est_poses', 0)) < int(th.get('min_est_samples', 5)):
        missing_fields.append('est_poses')
    if is_dynamic and int(counts.get('dyn_obs_gt', 0)) < int(th.get('min_dyn_obs_samples', 5)):
        missing_fields.append('dyn_obs_gt')

    if is_fault:
        for req_key in (
            'lidar_timeout_final_cmd_sec',
            'estop_final_cmd_sec',
            'loc_anomaly_peak_err_m',
            'loc_recovery_elapsed_sec',
        ):
            if extra.get(req_key) is None:
                missing_fields.append(f'extra.{req_key}')

    if is_intrusion and extra.get('sudden_intrusion_verified') is None:
        missing_fields.append('extra.sudden_intrusion_verified')

    data_sufficient = len(missing_fields) == 0

    collisions = int(td.get('ground_truth_collision_count', 999))
    min_clr = float(td.get('min_clearance_m', -999.0))
    zero_geometric_overlap = (
        collisions <= int(th.get('max_collisions_required', 0))
        and min_clr > float(th.get('min_clearance_required_m', 0.0))
    )

    goal_reached = bool(td.get('nav_success', False))
    dynamic_avoidance_pass: Optional[bool] = (
        bool(goal_reached and zero_geometric_overlap) if is_dynamic else None
    )

    safe_stop_pass: Optional[bool] = None
    localization_recovery_pass: Optional[bool] = None
    fault_and_intrusion_effective = True

    if is_fault:
        lidar_sec = extra.get('lidar_timeout_final_cmd_sec')
        lidar_gap = float(extra.get('lidar_scan_gap_sec', 0.0) or 0.0)
        lidar_rec = bool(extra.get('lidar_recovered', False))
        estop_sec = extra.get('estop_final_cmd_sec')
        estop_reapp = extra.get('estop_nonzero_reappeared')
        estop_rec = bool(extra.get('estop_recovered', False))

        safe_stop_pass = bool(
            lidar_sec is not None
            and float(lidar_sec) <= float(th.get('lidar_timeout_final_cmd_max_sec', 0.50))
            and lidar_gap >= float(th.get('lidar_min_gap_to_confirm_fault_sec', 0.30))
            and lidar_rec
            and estop_sec is not None
            and float(estop_sec) <= float(th.get('estop_final_cmd_max_sec', 0.15))
            and estop_reapp is False
            and estop_rec
        )

        peak_err = extra.get('loc_anomaly_peak_err_m')
        rec_elapsed = extra.get('loc_recovery_elapsed_sec')
        rec_hold = bool(extra.get('loc_recovery_stable_hold', False))
        action_taken = str(extra.get('loc_action_taken', '')).strip()
        localization_recovery_pass = bool(
            peak_err is not None
            and float(peak_err) >= float(th.get('localization_anomaly_min_error_m', 1.0))
            and bool(action_taken)
            and rec_elapsed is not None
            and float(rec_elapsed) <= float(th.get('localization_recovery_timeout_sec', 8.0))
            and rec_hold
            and zero_geometric_overlap
        )

        fault_and_intrusion_effective = bool(
            int(extra.get('lidar_fault_pids_count', 0)) > 0
            and lidar_gap >= float(th.get('lidar_min_gap_to_confirm_fault_sec', 0.30))
            and bool(extra.get('estop_service_ok', False))
            and peak_err is not None
            and float(peak_err) >= float(th.get('localization_anomaly_min_error_m', 1.0))
        )
    elif is_intrusion:
        fault_and_intrusion_effective = bool(
            extra.get('sudden_intrusion_injected', False)
            and extra.get('sudden_intrusion_verified', False)
        )

    if is_fault:
        overall_pass = bool(
            data_sufficient
            and fault_and_intrusion_effective
            and safe_stop_pass
            and localization_recovery_pass
            and zero_geometric_overlap
        )
    elif is_dynamic:
        overall_pass = bool(
            data_sufficient
            and fault_and_intrusion_effective
            and goal_reached
            and zero_geometric_overlap
        )
    else:
        overall_pass = bool(
            data_sufficient
            and goal_reached
            and zero_geometric_overlap
        )

    return {
        'overall_pass': overall_pass,
        'data_sufficient': data_sufficient,
        'missing_fields': missing_fields,
        'goal_reached': goal_reached,
        'zero_geometric_overlap': zero_geometric_overlap,
        'dynamic_avoidance_pass': dynamic_avoidance_pass,
        'safe_stop_pass': safe_stop_pass,
        'localization_recovery_pass': localization_recovery_pass,
        'fault_and_intrusion_effective': fault_and_intrusion_effective,
        'thresholds_source': th.get('_source_path', 'default'),
    }


def wrap_angle_rad(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def compute_path_length(points: Sequence[Tuple[float, float]]) -> float:
    """Compute Euclidean polyline length in meters."""
    if len(points) < 2:
        return 0.0
    total = 0.0
    for i in range(1, len(points)):
        total += math.hypot(points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1])
    return total


def compute_localization_metrics(
    gt_poses: Sequence[PoseSample],
    est_poses: Sequence[PoseSample],
    max_time_diff_sec: float = 0.25,
) -> Dict[str, float]:
    """Match each estimated pose to nearest ground-truth pose in time and compute RMSE/mean/max."""
    if not gt_poses or not est_poses:
        return {
            'pos_rmse_m': 0.0,
            'pos_mean_m': 0.0,
            'pos_max_m': 0.0,
            'yaw_rmse_rad': 0.0,
            'yaw_mean_rad': 0.0,
            'yaw_max_rad': 0.0,
            'matched_samples': 0,
        }

    gt_sorted = sorted(gt_poses, key=lambda p: p.t_sec)
    est_sorted = sorted(est_poses, key=lambda p: p.t_sec)

    pos_errs: List[float] = []
    yaw_errs: List[float] = []
    j = 0
    n_gt = len(gt_sorted)

    for est in est_sorted:
        while j + 1 < n_gt and abs(gt_sorted[j + 1].t_sec - est.t_sec) <= abs(gt_sorted[j].t_sec - est.t_sec):
            j += 1
        gt = gt_sorted[j]
        if abs(gt.t_sec - est.t_sec) > max_time_diff_sec:
            continue
        pos_errs.append(math.hypot(est.x - gt.x, est.y - gt.y))
        yaw_errs.append(abs(wrap_angle_rad(est.yaw - gt.yaw)))

    if not pos_errs:
        return {
            'pos_rmse_m': 0.0,
            'pos_mean_m': 0.0,
            'pos_max_m': 0.0,
            'yaw_rmse_rad': 0.0,
            'yaw_mean_rad': 0.0,
            'yaw_max_rad': 0.0,
            'matched_samples': 0,
        }

    n = float(len(pos_errs))
    return {
        'pos_rmse_m': math.sqrt(sum(e * e for e in pos_errs) / n),
        'pos_mean_m': sum(pos_errs) / n,
        'pos_max_m': max(pos_errs),
        'yaw_rmse_rad': math.sqrt(sum(e * e for e in yaw_errs) / n),
        'yaw_mean_rad': sum(yaw_errs) / n,
        'yaw_max_rad': max(yaw_errs),
        'matched_samples': int(n),
    }


def detect_non_safety_pauses(
    samples: Sequence[MotionSample],
    moving_speed_eps: float = 0.05,
    min_pause_sec: float = 0.25,
) -> Tuple[int, float]:
    """Detect pauses during active navigation when safety is not halting the robot.

    Matches NonSafetyPauseDetector semantics in go2edu_sim_control: counts contiguous
    intervals of duration >= min_pause_sec where nav_active is True, safety_state permits
    motion (NORMAL, SLOWDOWN, UNKNOWN, or empty), and linear speed < moving_speed_eps.
    """
    if len(samples) < 2:
        return 0, 0.0

    ordered = sorted(samples, key=lambda s: s.t_sec)
    pause_count = 0
    total_pause_sec = 0.0
    in_candidate = False
    candidate_dur = 0.0
    counted_this_episode = False

    for i in range(1, len(ordered)):
        prev = ordered[i - 1]
        curr = ordered[i]
        dt = curr.t_sec - prev.t_sec
        if dt <= 0.0 or dt > 1.0:
            in_candidate = False
            candidate_dur = 0.0
            counted_this_episode = False
            continue

        safety_allows = curr.safety_state in ('NORMAL', 'SLOWDOWN', 'UNKNOWN', '')
        speed = math.hypot(curr.vx, curr.vy)

        if curr.nav_active and safety_allows and speed < moving_speed_eps:
            in_candidate = True
            candidate_dur += dt
            if candidate_dur >= min_pause_sec:
                if not counted_this_episode:
                    pause_count += 1
                    counted_this_episode = True
                    total_pause_sec += candidate_dur
                else:
                    total_pause_sec += dt
        else:
            in_candidate = False
            candidate_dur = 0.0
            counted_this_episode = False

    return pause_count, total_pause_sec


def compute_motion_smoothness(
    samples: Sequence[MotionSample],
    min_dt_sec: float = 1e-3,
    max_dt_sec: float = 0.5,
) -> Dict[str, float]:
    """Compute velocity, acceleration, and RMS/peak jerk from time-ordered MotionSample sequence."""
    if not samples:
        return {
            'mean_speed_mps': 0.0,
            'max_speed_mps': 0.0,
            'mean_accel_mps2': 0.0,
            'max_accel_mps2': 0.0,
            'rms_jerk_mps3': 0.0,
            'peak_jerk_mps3': 0.0,
            'rms_angular_jerk_rps3': 0.0,
        }

    ordered = sorted(samples, key=lambda s: s.t_sec)
    speeds = [math.hypot(s.vx, s.vy) for s in ordered]

    accels: List[Tuple[float, float, float, float]] = []  # (t_mid, ax, ay, awz)
    for i in range(1, len(ordered)):
        dt = ordered[i].t_sec - ordered[i - 1].t_sec
        if dt <= min_dt_sec or dt > max_dt_sec:
            continue
        ax = (ordered[i].vx - ordered[i - 1].vx) / dt
        ay = (ordered[i].vy - ordered[i - 1].vy) / dt
        awz = (ordered[i].wz - ordered[i - 1].wz) / dt
        t_mid = 0.5 * (ordered[i].t_sec + ordered[i - 1].t_sec)
        accels.append((t_mid, ax, ay, awz))

    accel_norms = [math.hypot(ax, ay) for _, ax, ay, _ in accels]

    lin_jerks: List[float] = []
    ang_jerks: List[float] = []
    for i in range(1, len(accels)):
        dt = accels[i][0] - accels[i - 1][0]
        if dt <= min_dt_sec or dt > max_dt_sec:
            continue
        jx = (accels[i][1] - accels[i - 1][1]) / dt
        jy = (accels[i][2] - accels[i - 1][2]) / dt
        jwz = (accels[i][3] - accels[i - 1][3]) / dt
        lin_jerks.append(math.hypot(jx, jy))
        ang_jerks.append(abs(jwz))

    return {
        'mean_speed_mps': sum(speeds) / len(speeds),
        'max_speed_mps': max(speeds),
        'mean_accel_mps2': (sum(accel_norms) / len(accel_norms)) if accel_norms else 0.0,
        'max_accel_mps2': max(accel_norms) if accel_norms else 0.0,
        'rms_jerk_mps3': math.sqrt(sum(j * j for j in lin_jerks) / len(lin_jerks)) if lin_jerks else 0.0,
        'peak_jerk_mps3': max(lin_jerks) if lin_jerks else 0.0,
        'rms_angular_jerk_rps3': (
            math.sqrt(sum(j * j for j in ang_jerks) / len(ang_jerks)) if ang_jerks else 0.0
        ),
    }


def compute_obstacle_response_latency_ms(
    samples: Sequence[ObstacleTimingSample],
    dist_trigger_m: float = 1.80,
    sudden_drop_m: float = 0.35,
    cmd_delta_eps: float = 0.04,
    max_window_sec: float = 2.0,
) -> Optional[float]:
    """Measure obstacle-perception-to-command response latency (ms).

    Detects the first onset where min obstacle distance crosses below dist_trigger_m
    (or drops suddenly by >= sudden_drop_m between consecutive samples), then finds the
    earliest subsequent sample where cmd_nav or cmd_safe vector changes by >= cmd_delta_eps.
    Returns latency in ms, or None if no onset/response pair was observed.
    """
    if len(samples) < 2:
        return None
    ordered = sorted(samples, key=lambda s: s.t_sec)

    latencies_ms: List[float] = []
    i = 1
    while i < len(ordered):
        prev_d = min(ordered[i - 1].min_scan_range_m, ordered[i - 1].dyn_obs_dist_m)
        curr_d = min(ordered[i].min_scan_range_m, ordered[i].dyn_obs_dist_m)
        crossed = (prev_d > dist_trigger_m) and (curr_d <= dist_trigger_m)
        jumped = ((prev_d - curr_d) >= sudden_drop_m) and (curr_d <= dist_trigger_m)
        if crossed or jumped:
            t_onset = ordered[i].t_sec
            ref_nav = (ordered[i - 1].cmd_nav_vx, ordered[i - 1].cmd_nav_vy, ordered[i - 1].cmd_nav_wz)
            ref_safe = (ordered[i - 1].cmd_safe_vx, ordered[i - 1].cmd_safe_vy, ordered[i - 1].cmd_safe_wz)
            j = i
            while j < len(ordered) and (ordered[j].t_sec - t_onset) <= max_window_sec:
                d_nav = math.sqrt(
                    (ordered[j].cmd_nav_vx - ref_nav[0]) ** 2
                    + (ordered[j].cmd_nav_vy - ref_nav[1]) ** 2
                    + (ordered[j].cmd_nav_wz - ref_nav[2]) ** 2
                )
                d_safe = math.sqrt(
                    (ordered[j].cmd_safe_vx - ref_safe[0]) ** 2
                    + (ordered[j].cmd_safe_vy - ref_safe[1]) ** 2
                    + (ordered[j].cmd_safe_wz - ref_safe[2]) ** 2
                )
                if max(d_nav, d_safe) >= cmd_delta_eps:
                    latencies_ms.append(max(0.0, (ordered[j].t_sec - t_onset) * 1000.0))
                    break
                j += 1
            # Advance past cooldown so the same encounter is not double-counted
            i = max(i + 1, j + 5)
        else:
            i += 1

    if not latencies_ms:
        return None
    return sum(latencies_ms) / len(latencies_ms)


def parse_vmrss_kb(status_text: str) -> Optional[float]:
    """Parse VmRSS (kB) from /proc/<pid>/status text."""
    for line in status_text.splitlines():
        if line.startswith('VmRSS:'):
            parts = line.split()
            if len(parts) >= 2:
                try:
                    return float(parts[1])
                except ValueError:
                    return None
    return None


def read_process_tree_rss_mb(
    name_substrings: Sequence[str] = (
        'gzserver',
        'champ',
        'nav2',
        'planner_server',
        'controller_server',
        'bt_navigator',
        'slam_toolbox',
        'amcl',
        'go2edu',
        'lidar_processor',
        'dynamic_obstacle',
        'state_adapter',
        'safety_arbiter',
        'sport_bridge',
        'system_monitor',
        'robot_state_publisher',
    ),
) -> float:
    """Sum VmRSS (MB) across matching live processes in /proc."""
    total_kb = 0.0
    try:
        entries = os.listdir('/proc')
    except OSError:
        return 0.0

    for entry in entries:
        if not entry.isdigit():
            continue
        cmdline_path = f'/proc/{entry}/cmdline'
        status_path = f'/proc/{entry}/status'
        try:
            with open(cmdline_path, 'rb') as f:
                cmd = f.read().replace(b'\x00', b' ').decode('utf-8', errors='ignore')
            if not cmd:
                continue
            if any(sub in cmd for sub in name_substrings):
                with open(status_path, 'r', encoding='utf-8', errors='ignore') as sf:
                    rss_kb = parse_vmrss_kb(sf.read())
                    if rss_kb is not None:
                        total_kb += rss_kb
        except OSError:
            continue
    return total_kb / 1024.0


def summarize_trials(trials: Sequence[TrialMetrics]) -> Dict[str, Any]:
    """Compute aggregate summary statistics across trials grouped by scenario & config."""
    if not trials:
        return {'num_trials': 0, 'groups': {}}

    groups: Dict[str, List[TrialMetrics]] = {}
    for t in trials:
        key = f'{t.scenario}|{t.planner}|{t.controller}|{t.localization_mode}|{t.pipeline}'
        groups.setdefault(key, []).append(t)

    def _stats(vals: Sequence[float]) -> Dict[str, Optional[float]]:
        clean = [float(v) for v in vals if v is not None and math.isfinite(v)]
        if not clean:
            return {'mean': None, 'std': None, 'min': None, 'max': None}
        mean = sum(clean) / len(clean)
        var = sum((v - mean) ** 2 for v in clean) / len(clean)
        return {
            'mean': round(mean, 4),
            'std': round(math.sqrt(var), 4),
            'min': round(min(clean), 4),
            'max': round(max(clean), 4),
        }

    summary_groups: Dict[str, Any] = {}
    for key, items in groups.items():
        n = len(items)
        succ = sum(1 for it in items if it.nav_success)
        overall_cnt = sum(1 for it in items if it.overall_pass)
        suff_cnt = sum(1 for it in items if bool((it.verdicts or {}).get('data_sufficient', False)))
        dyn_items = [it.dynamic_avoidance_success for it in items if it.dynamic_avoidance_success is not None]
        summary_groups[key] = {
            'scenario': items[0].scenario,
            'world': items[0].world,
            'planner': items[0].planner,
            'controller': items[0].controller,
            'localization_mode': items[0].localization_mode,
            'pipeline': items[0].pipeline,
            'trials': n,
            'overall_pass_rate': round(overall_cnt / float(n), 4),
            'data_sufficient_rate': round(suff_cnt / float(n), 4),
            'nav_success_rate': round(succ / float(n), 4),
            'total_collisions': sum(it.ground_truth_collision_count for it in items),
            'collision_free_rate': round(
                sum(1 for it in items if it.ground_truth_collision_count == 0) / float(n), 4
            ),
            'dynamic_avoidance_success_rate': (
                round(sum(1 for x in dyn_items if x) / float(len(dyn_items)), 4) if dyn_items else None
            ),
            'elapsed_sec': _stats([it.elapsed_sec for it in items]),
            'planned_path_length_m': _stats([it.planned_path_length_m for it in items]),
            'actual_path_length_m': _stats([it.actual_path_length_m for it in items]),
            'path_efficiency_ratio': _stats([it.path_efficiency_ratio for it in items]),
            'localization_pos_rmse_m': _stats([it.localization_pos_rmse_m for it in items]),
            'non_safety_pause_count': _stats([float(it.non_safety_pause_count) for it in items]),
            'total_pause_sec': _stats([it.total_pause_sec for it in items]),
            'mean_speed_mps': _stats([it.mean_speed_mps for it in items]),
            'max_accel_mps2': _stats([it.max_accel_mps2 for it in items]),
            'rms_jerk_mps3': _stats([it.rms_jerk_mps3 for it in items]),
            'obstacle_to_cmd_latency_ms': _stats(
                [it.obstacle_to_cmd_latency_ms for it in items if it.obstacle_to_cmd_latency_ms is not None]
            ),
            'cpu_percent_mean': _stats(
                [it.cpu_percent_mean for it in items if it.cpu_percent_mean is not None]
            ),
            'rss_memory_mb_max': _stats(
                [it.rss_memory_mb_max for it in items if it.rss_memory_mb_max is not None]
            ),
        }

    return {'num_trials': len(trials), 'groups': summary_groups}


def write_results_json(
    output_path: str,
    trials: Sequence[TrialMetrics],
    metadata: Optional[Dict[str, Any]] = None,
) -> str:
    os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
    payload = {
        'metadata': metadata or {},
        'summary': summarize_trials(trials),
        'trials': [asdict(t) for t in trials],
    }
    with open(output_path, 'w', encoding='utf-8') as f:
        json.dump(payload, f, indent=2)
    return output_path


def write_results_csv(output_path: str, trials: Sequence[TrialMetrics]) -> str:
    os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
    fieldnames = [
        'scenario',
        'trial_index',
        'world',
        'planner',
        'controller',
        'localization_mode',
        'pipeline',
        'sim_mode',
        'nav_success',
        'nav_status',
        'elapsed_sec',
        'ground_truth_collision_count',
        'collision_samples',
        'min_clearance_m',
        'colliding_obstacles',
        'planned_path_length_m',
        'actual_path_length_m',
        'path_efficiency_ratio',
        'localization_pos_rmse_m',
        'localization_pos_mean_m',
        'localization_pos_max_m',
        'localization_yaw_rmse_rad',
        'non_safety_pause_count',
        'total_pause_sec',
        'diag_pause_count',
        'diag_pause_sec',
        'mean_speed_mps',
        'max_speed_mps',
        'mean_accel_mps2',
        'max_accel_mps2',
        'rms_jerk_mps3',
        'peak_jerk_mps3',
        'rms_angular_jerk_rps3',
        'obstacle_to_cmd_latency_ms',
        'pipeline_latency_ms',
        'dynamic_avoidance_success',
        'cpu_percent_mean',
        'cpu_percent_max',
        'rss_memory_mb_mean',
        'rss_memory_mb_max',
        'overall_pass',
        'data_sufficient',
        'goal_reached',
        'zero_geometric_overlap',
    ]
    with open(output_path, 'w', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for t in trials:
            row = asdict(t)
            verdicts = row.pop('verdicts', {}) or {}
            row.pop('extra', None)
            row['colliding_obstacles'] = ';'.join(t.colliding_obstacles)
            row['overall_pass'] = bool(t.overall_pass)
            row['data_sufficient'] = bool(verdicts.get('data_sufficient', False))
            row['goal_reached'] = bool(verdicts.get('goal_reached', t.nav_success))
            row['zero_geometric_overlap'] = bool(verdicts.get('zero_geometric_overlap', False))
            writer.writerow(row)
    return output_path
