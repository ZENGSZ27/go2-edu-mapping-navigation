"""Automated headless Gazebo scenario benchmark runner for Go2 EDU (Scenarios A-E)."""

from __future__ import annotations

import argparse
from dataclasses import asdict
import json
import math
import os
import signal
import subprocess
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import yaml

from go2edu_benchmark.collision_checker import (
    CollisionEpisodeTracker,
    RobotFootprint,
    load_dynamic_obstacle_shapes,
    load_world_collision_model,
    poses_to_dynamic_obstacles,
)
from go2edu_benchmark.metrics import (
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
    first_sustained_below,
    load_acceptance_thresholds,
    read_process_tree_rss_mb,
    summarize_trials,
    write_results_csv,
    write_results_json,
)

RAW_NAV2_BT_XML = (
    '/opt/ros/humble/share/nav2_bt_navigator/behavior_trees/'
    'navigate_to_pose_w_replanning_and_recovery.xml'
)

CLEANUP_PATTERNS = (
    'gzserver',
    'gzclient',
    'ros2 launch',
    'go2edu_motion_adapter',
    'quadruped_controller',
    'controller_manager',
    'spawner',
    'lidar_processor_node',
    'dynamic_obstacle_tracker_node',
    'dynamic_obstacle_manager',
    'state_adapter_node',
    'safety_arbiter_node',
    'sport_bridge_node',
    'system_monitor.py',
    'robot_state_publisher',
    'slam_toolbox',
    'amcl',
    'map_server',
    'planner_server',
    'controller_server',
    'smoother_server',
    'behavior_server',
    'bt_navigator',
    'waypoint_follower',
    'velocity_smoother',
    'collision_monitor',
    'lifecycle_manager',
)


def resolve_ws_paths(ws_dir: Optional[str] = None) -> Dict[str, str]:
    """Resolve workspace, maps, results, and config paths."""
    if ws_dir:
        ws = os.path.abspath(ws_dir)
    else:
        here = os.path.dirname(os.path.abspath(__file__))
        # When running from src/go2edu_benchmark/go2edu_benchmark/
        candidate = os.path.normpath(os.path.join(here, '..', '..', '..'))
        if os.path.isdir(os.path.join(candidate, 'maps')) and os.path.isdir(os.path.join(candidate, 'src')):
            ws = candidate
        else:
            ws = os.environ.get(
                'GO2EDU_WS_DIR',
                '/mnt/e/AI-AGENT/ANTIGRAVITY-PROJECT/unitree-go2w-wsl2/go2edu_ws',
            )

    try:
        from ament_index_python.packages import get_package_share_directory
        pkg_bench = get_package_share_directory('go2edu_benchmark')
        pkg_gazebo = get_package_share_directory('go2edu_gazebo')
        scenarios_yaml = os.path.join(pkg_bench, 'config', 'scenarios.yaml')
        thresholds_yaml = os.path.join(pkg_bench, 'config', 'acceptance_thresholds.yaml')
        world_bounds_yaml = os.path.join(pkg_gazebo, 'config', 'world_bounds.yaml')
        dyn_obs_yaml = os.path.join(pkg_gazebo, 'config', 'dynamic_obstacles.yaml')
    except Exception:
        scenarios_yaml = os.path.join(ws, 'src', 'go2edu_benchmark', 'config', 'scenarios.yaml')
        thresholds_yaml = os.path.join(ws, 'src', 'go2edu_benchmark', 'config', 'acceptance_thresholds.yaml')
        world_bounds_yaml = os.path.join(ws, 'src', 'go2edu_gazebo', 'config', 'world_bounds.yaml')
        dyn_obs_yaml = os.path.join(ws, 'src', 'go2edu_gazebo', 'config', 'dynamic_obstacles.yaml')

    return {
        'ws_dir': ws,
        'maps_dir': os.path.join(ws, 'maps'),
        'results_dir': os.path.join(ws, 'results'),
        'scenarios_yaml': scenarios_yaml,
        'thresholds_yaml': thresholds_yaml,
        'world_bounds_yaml': world_bounds_yaml,
        'dyn_obs_yaml': dyn_obs_yaml,
    }


def load_scenarios_config(scenarios_yaml: str) -> Dict[str, Any]:
    with open(scenarios_yaml, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f) or {}


def _ancestor_pids() -> set:
    """Return all ancestor PIDs of the current process (including self) so cleanup never kills them."""
    ancestors = set()
    pid = os.getpid()
    while pid > 1 and pid not in ancestors:
        ancestors.add(pid)
        try:
            with open(f'/proc/{pid}/stat', 'r', encoding='utf-8') as f:
                stat_text = f.read()
            rparen = stat_text.rfind(')')
            ppid = int(stat_text[rparen + 2 :].split()[1])
            pid = ppid
        except Exception:
            break
    ancestors.add(1)
    return ancestors


def _find_run_pids(
    run_id: str = '',
    root_pids: Sequence[int] = (),
    cmd_substr: Optional[str] = None,
) -> List[int]:
    """Find PIDs belonging strictly to this benchmark run via GO2EDU_RUN_ID env or process ancestry."""
    ancestors = _ancestor_pids()
    root_set = {int(p) for p in root_pids if p and int(p) > 1}
    if not run_id and not root_set:
        return []

    env_token = f'GO2EDU_RUN_ID={run_id}'.encode('utf-8') if run_id else b''
    # Build ppid map once to walk descendants of root_set cleanly
    ppid_map: Dict[int, int] = {}
    cmds: Dict[int, str] = {}
    matched: List[int] = []
    try:
        entries = os.listdir('/proc')
    except OSError:
        return []

    for entry in entries:
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid in ancestors:
            continue
        try:
            with open(f'/proc/{pid}/stat', 'r', encoding='utf-8') as f:
                st = f.read()
            rparen = st.rfind(')')
            ppid_map[pid] = int(st[rparen + 2 :].split()[1])
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                cmds[pid] = f.read().replace(b'\x00', b' ').decode('utf-8', errors='ignore')
        except OSError:
            continue

    def _is_descendant(pid: int) -> bool:
        cur = pid
        seen = set()
        while cur > 1 and cur not in seen:
            if cur in root_set:
                return True
            seen.add(cur)
            cur = ppid_map.get(cur, 0)
        return False

    for pid, cmd in cmds.items():
        if not cmd:
            continue
        if cmd_substr and cmd_substr not in cmd:
            continue
        belongs = _is_descendant(pid)
        if not belongs and env_token:
            try:
                with open(f'/proc/{pid}/environ', 'rb') as f:
                    if env_token in f.read():
                        belongs = True
            except OSError:
                pass
        if belongs:
            matched.append(pid)
    return matched


def cleanup_stray_ros_gazebo(
    run_id: str = '',
    root_pids: Sequence[int] = (),
    force_global: bool = False,
) -> None:
    """Cleanup ONLY processes scoped to (run_id, root_pids). Global kill requires force_global=True."""
    if not run_id and not root_pids and not force_global:
        return

    if run_id or root_pids:
        targets = _find_run_pids(run_id=run_id, root_pids=root_pids)
    else:
        ancestors = _ancestor_pids()
        skip_tokens = ('run_scenario_benchmark', 'run_all_tests', '/bin/bash -c')
        targets = []
        for entry in os.listdir('/proc'):
            if not entry.isdigit() or int(entry) in ancestors:
                continue
            try:
                cmd = open(f'/proc/{entry}/cmdline', 'rb').read().replace(b'\x00', b' ').decode('utf-8', errors='ignore')
                if cmd and not any(tok in cmd for tok in skip_tokens) and any(p in cmd for p in CLEANUP_PATTERNS):
                    targets.append(int(entry))
            except OSError:
                continue

    for pid in targets:
        try:
            os.kill(pid, signal.SIGTERM)
        except OSError:
            pass
    if targets:
        time.sleep(0.6)
        rem = _find_run_pids(run_id=run_id, root_pids=root_pids) if (run_id or root_pids) else targets
        for pid in rem:
            try:
                os.kill(pid, signal.SIGKILL)
            except OSError:
                pass
        time.sleep(0.4)


def terminate_launch_process(
    proc: Optional[subprocess.Popen],
    run_id: str = '',
    root_pids: Sequence[int] = (),
) -> None:
    if proc is None:
        return
    try:
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, signal.SIGTERM)
    except Exception:
        try:
            proc.terminate()
        except Exception:
            pass
    try:
        proc.wait(timeout=6.0)
    except Exception:
        try:
            pgid = os.getpgid(proc.pid)
            os.killpg(pgid, signal.SIGKILL)
        except Exception:
            try:
                proc.kill()
            except Exception:
                pass
    if run_id or root_pids:
        cleanup_stray_ros_gazebo(run_id=run_id, root_pids=root_pids)


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quat(yaw: float) -> Tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw))


def _configure_raw_nav2_params() -> None:
    """Disable Go2 continuous smoothing features on motion_adapter for raw Nav2 A/B comparison."""
    overrides = [
        ('turn_arc_min_linear_ratio', '0.0'),
        ('feedforward_gain', '0.0'),
        ('max_jerk_vx', '80.0'),
        ('max_jerk_vy', '80.0'),
        ('max_jerk_wz', '120.0'),
        ('max_accel_vx', '3.0'),
        ('max_accel_vy', '2.5'),
        ('max_accel_wz', '4.0'),
    ]
    for param, val in overrides:
        subprocess.run(
            ['ros2', 'param', 'set', '/go2edu_motion_adapter', param, val],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=5,
        )


def _run_ros_trial(
    scenario_key: str,
    run_cfg: Dict[str, Any],
    trial_index: int,
    paths: Dict[str, str],
    planner: str,
    controller: str,
    localization_mode: str,
    pipeline: str,
    sim_mode: str,
    reuse_running: bool,
    startup_wait_sec: float,
    goal_timeout_sec: float,
    phase_offset_sec: float = 0.0,
    enabled_obstacles: str = '',
    odom_noise: bool = False,
    trace_dir: str = '',
    no_intrusion: bool = False,
    thresholds: Optional[Dict[str, Any]] = None,
) -> TrialMetrics:
    os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
    os.environ.pop('CYCLONEDDS_URI', None)
    os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')
    os.environ.setdefault('ROS_DOMAIN_ID', '94')
    os.environ.setdefault('GAZEBO_MASTER_URI', 'http://127.0.0.1:11364')

    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseArray, PoseStamped, PoseWithCovarianceStamped, Twist
    from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan, PointCloud2
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    import tf2_ros

    th = thresholds if thresholds is not None else load_acceptance_thresholds(paths.get('thresholds_yaml'))
    world = str(run_cfg['world'])
    map_yaml = os.path.join(paths['maps_dir'], str(run_cfg['map_yaml']))
    posegraph = os.path.join(paths['maps_dir'], str(run_cfg.get('posegraph', '')))
    spawn = run_cfg.get('spawn', {'x': 0.0, 'y': 0.0, 'z': 0.28, 'yaw': 0.0})
    dyn_obs_flag = 'true' if bool(run_cfg.get('dynamic_obstacles', False)) else 'false'
    odom_noise_flag = 'true' if odom_noise else 'false'

    run_id = f"go2edu_{time.strftime('%Y%m%d_%H%M%S')}_{os.getpid()}_{scenario_key}_{trial_index}"
    child_env = os.environ.copy()
    child_env['GO2EDU_RUN_ID'] = run_id
    child_env['GAZEBO_MODEL_DATABASE_URI'] = ''

    collision_model = load_world_collision_model(
        paths['world_bounds_yaml'], world, robot=RobotFootprint(0.36, 0.20, 0.0)
    )
    dyn_specs = load_dynamic_obstacle_shapes(paths['dyn_obs_yaml'])

    launch_proc: Optional[subprocess.Popen] = None
    nav_launch_proc: Optional[subprocess.Popen] = None
    root_pids: List[int] = []
    if not reuse_running:
        if pipeline == 'raw_nav2' and os.path.isfile(RAW_NAV2_BT_XML):
            sim_cmd = [
                'ros2', 'launch', '--noninteractive', 'go2edu_bringup', 'simulation.launch.py',
                'gui:=false',
                'rviz:=false',
                f'sim_mode:={sim_mode}',
                f'world:={world}',
                f"x:={spawn.get('x', 0.0)}",
                f"y:={spawn.get('y', 0.0)}",
                f"z:={spawn.get('z', 0.28)}",
                f"yaw:={spawn.get('yaw', 0.0)}",
                f'dynamic_obstacles:={dyn_obs_flag}',
                f'phase_offset_sec:={phase_offset_sec}',
                f'odom_noise_enabled:={odom_noise_flag}',
            ]
            if enabled_obstacles:
                sim_cmd.append(f'enabled_obstacles:={enabled_obstacles}')
            launch_proc = subprocess.Popen(
                sim_cmd,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
                env=child_env,
            )
            root_pids.append(launch_proc.pid)
            time.sleep(4.0)
            nav_cmd = [
                'ros2', 'launch', '--noninteractive', 'go2edu_navigation', 'navigation.launch.py',
                f'planner:={planner}',
                f'controller:={controller}',
                f'localization_mode:={localization_mode}',
                f'map:={map_yaml}',
                f'posegraph:={posegraph}',
                'use_sim_time:=true',
                'launch_localization:=true',
                f'bt_xml:={RAW_NAV2_BT_XML}',
            ]
            nav_launch_proc = subprocess.Popen(
                nav_cmd,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
                env=child_env,
            )
            root_pids.append(nav_launch_proc.pid)
        else:
            launch_cmd = [
                'ros2', 'launch', '--noninteractive', 'go2edu_bringup', 'full_system.launch.py',
                'mode:=navigation',
                'gui:=false',
                'rviz:=false',
                f'sim_mode:={sim_mode}',
                f'world:={world}',
                f'map:={map_yaml}',
                f'posegraph:={posegraph}',
                f'planner:={planner}',
                f'controller:={controller}',
                f'localization_mode:={localization_mode}',
                f"x:={spawn.get('x', 0.0)}",
                f"y:={spawn.get('y', 0.0)}",
                f"z:={spawn.get('z', 0.28)}",
                f"yaw:={spawn.get('yaw', 0.0)}",
                f'dynamic_obstacles:={dyn_obs_flag}',
                f'phase_offset_sec:={phase_offset_sec}',
                f'odom_noise_enabled:={odom_noise_flag}',
            ]
            if enabled_obstacles:
                launch_cmd.append(f'enabled_obstacles:={enabled_obstacles}')
            launch_proc = subprocess.Popen(
                launch_cmd,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
                env=child_env,
            )
            root_pids.append(launch_proc.pid)

    class BenchmarkObserver(Node):
        def __init__(self) -> None:
            super().__init__(
                'go2edu_benchmark_observer',
                parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)],
            )
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

            self.nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
            self.nav_thru_client = ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
            self.estop_cli = self.create_client(Trigger, '/go2edu/safety/estop')
            self.release_estop_cli = self.create_client(Trigger, '/go2edu/safety/release_estop')
            self.intrusion_pub = self.create_publisher(String, '/go2edu/sim/intrusion_override', 10)
            self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

            self.recording = False
            self.nav_active = False
            self.safety_state = 'NORMAL'
            self.latest_gt: Optional[PoseSample] = None
            self.latest_gt_twist = (0.0, 0.0, 0.0)
            self.latest_est: Optional[PoseSample] = None
            self.latest_dyn_poses: List[Tuple[float, float, float]] = []
            self.latest_scan_min = 99.0
            self.last_scan_mono = 0.0
            self.latest_cmd_nav = (0.0, 0.0, 0.0)
            self.latest_cmd_monitored = (0.0, 0.0, 0.0)
            self.latest_cmd_safe = (0.0, 0.0, 0.0)
            self.latest_cmd_final = (0.0, 0.0, 0.0)
            self.latest_diag: Dict[str, Any] = {}
            self.latest_plan_len = 0.0
            self.latest_plan_pts: List[Tuple[float, float]] = []
            self.accumulated_plan_len = 0.0
            self.segment_plan_captured = False

            self.scan_count = 0
            self.safety_msg_count = 0
            self.cmd_final_count = 0
            self.dyn_obs_gt_count = 0
            self.cmd_final_events: List[Tuple[float, float]] = []
            self.cmd_safe_events: List[Tuple[float, float]] = []

            self.gt_poses: List[PoseSample] = []
            self.est_poses: List[PoseSample] = []
            self.motion_samples: List[MotionSample] = []
            self.timing_samples: List[ObstacleTimingSample] = []
            self.cpu_samples: List[float] = []
            self.rss_samples: List[float] = []
            self.diag_pause_max_count = 0
            self.diag_pause_max_sec = 0.0
            self.pipeline_latencies: List[float] = []
            self.collision_tracker = CollisionEpisodeTracker()

            self.latest_dyn_info: Dict[str, Any] = {}
            self.latest_pred_cloud_min_d = 99.0
            self.latest_pred_cloud_pts = 0
            self.latest_pred_cloud_stamp = 0.0
            self.latest_costmap_obs_max_cost = -1
            self.timeline_rows: List[Dict[str, Any]] = []

            self.create_subscription(Odometry, '/ground_truth/odom', self._gt_cb, 20)
            self.create_subscription(PoseArray, '/go2edu/sim/obstacles_gt', self._obs_gt_cb, 10)
            self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)
            self.create_subscription(Twist, '/cmd_vel_nav', self._cmd_nav_cb, 10)
            self.create_subscription(Twist, '/cmd_vel_monitored', self._cmd_mon_cb, 10)
            self.create_subscription(Twist, '/cmd_vel_safe', self._cmd_safe_cb, 20)
            self.create_subscription(Twist, '/cmd_vel', self._cmd_final_cb, 50)
            self.create_subscription(Path, '/plan', self._plan_cb, 10)
            self.create_subscription(String, '/go2edu/safety/status', self._safety_cb, 20)
            self.create_subscription(String, '/go2edu/motion/diagnostics', self._diag_cb, 10)
            self.create_subscription(String, '/go2edu/health/system', self._health_cb, 10)
            if trace_dir:
                self.create_subscription(String, '/go2edu/obstacles/dynamic_info', self._dyn_info_cb, 10)
                self.create_subscription(PointCloud2, '/go2edu/obstacles/predicted_cloud', self._pred_cloud_cb, 10)
                self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self._costmap_cb, 5)

            self._last_rss_wall = 0.0
            self._last_tf_wall = 0.0

        def now_sec(self) -> float:
            ns = self.get_clock().now().nanoseconds
            return ns * 1e-9 if ns > 0 else time.monotonic()

        def _gt_cb(self, msg: Odometry) -> None:
            t = self.now_sec()
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
            sample = PoseSample(t_sec=t, x=p.x, y=p.y, yaw=yaw)
            self.latest_gt = sample
            self.latest_gt_twist = (
                msg.twist.twist.linear.x,
                msg.twist.twist.linear.y,
                msg.twist.twist.angular.z,
            )

            if not self.recording:
                return

            self.gt_poses.append(sample)
            self.motion_samples.append(
                MotionSample(
                    t_sec=t,
                    vx=self.latest_gt_twist[0],
                    vy=self.latest_gt_twist[1],
                    wz=self.latest_gt_twist[2],
                    cmd_vx=self.latest_cmd_final[0],
                    cmd_vy=self.latest_cmd_final[1],
                    cmd_wz=self.latest_cmd_final[2],
                    safety_state=self.safety_state,
                    nav_active=self.nav_active,
                )
            )

            dboxes, dcyls = poses_to_dynamic_obstacles(dyn_specs, self.latest_dyn_poses)
            res = collision_model.check_pose(p.x, p.y, yaw, dboxes, dcyls)
            self.collision_tracker.update(res)

            dyn_dist = 99.0
            for dx, dy, _ in self.latest_dyn_poses:
                dyn_dist = min(dyn_dist, math.hypot(dx - p.x, dy - p.y))

            self.timing_samples.append(
                ObstacleTimingSample(
                    t_sec=t,
                    min_scan_range_m=self.latest_scan_min,
                    dyn_obs_dist_m=dyn_dist,
                    cmd_nav_vx=self.latest_cmd_nav[0],
                    cmd_nav_vy=self.latest_cmd_nav[1],
                    cmd_nav_wz=self.latest_cmd_nav[2],
                    cmd_safe_vx=self.latest_cmd_safe[0],
                    cmd_safe_vy=self.latest_cmd_safe[1],
                    cmd_safe_wz=self.latest_cmd_safe[2],
                )
            )

            if trace_dir:
                self.timeline_rows.append({
                    'sim_t': round(t, 4),
                    'mono_t': round(time.monotonic(), 5),
                    'rx': round(p.x, 4),
                    'ry': round(p.y, 4),
                    'ryaw': round(yaw, 4),
                    'gt_vx': round(self.latest_gt_twist[0], 4),
                    'gt_vy': round(self.latest_gt_twist[1], 4),
                    'gt_wz': round(self.latest_gt_twist[2], 4),
                    'min_clearance_m': round(res.min_clearance_m, 4),
                    'colliding': res.colliding,
                    'colliding_obs': res.colliding_obstacles,
                    'dyn_gt': [(round(ox, 3), round(oy, 3)) for ox, oy, _ in self.latest_dyn_poses],
                    'scan_min_m': round(self.latest_scan_min, 4),
                    'tracker_moving': int(self.latest_dyn_info.get('moving_count', 0)),
                    'tracker_stamp': self.latest_dyn_info.get('stamp_sec'),
                    'pred_pts': self.latest_pred_cloud_pts,
                    'pred_min_d': round(self.latest_pred_cloud_min_d, 3),
                    'costmap_obs_max': self.latest_costmap_obs_max_cost,
                    'cmd_nav': [round(v, 3) for v in self.latest_cmd_nav],
                    'cmd_mon': [round(v, 3) for v in self.latest_cmd_monitored],
                    'cmd_safe': [round(v, 3) for v in self.latest_cmd_safe],
                    'cmd_final': [round(v, 3) for v in self.latest_cmd_final],
                    'safety_state': self.safety_state,
                })

            now_w = time.monotonic()
            if now_w - self._last_tf_wall >= 0.08:
                self._last_tf_wall = now_w
                self._sample_map_pose(t)
            if now_w - self._last_rss_wall >= 0.50:
                self._last_rss_wall = now_w
                self.rss_samples.append(read_process_tree_rss_mb())

        def _sample_map_pose(self, t_sec: float) -> None:
            try:
                if self.tf_buffer.can_transform('map', 'base_footprint', rclpy.time.Time()):
                    tf_msg = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
                    tr = tf_msg.transform.translation
                    rot = tf_msg.transform.rotation
                    ps = PoseSample(
                        t_sec=t_sec,
                        x=tr.x,
                        y=tr.y,
                        yaw=quat_to_yaw(rot.x, rot.y, rot.z, rot.w),
                    )
                    self.latest_est = ps
                    self.est_poses.append(ps)
            except Exception:
                pass

        def _obs_gt_cb(self, msg: PoseArray) -> None:
            if self.recording:
                self.dyn_obs_gt_count += 1
            self.latest_dyn_poses = [
                (
                    p.position.x,
                    p.position.y,
                    quat_to_yaw(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w),
                )
                for p in msg.poses
            ]

        def _scan_cb(self, msg: LaserScan) -> None:
            self.last_scan_mono = time.monotonic()
            if self.recording:
                self.scan_count += 1
            valid = [r for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
            self.latest_scan_min = min(valid) if valid else 99.0

        def _cmd_nav_cb(self, msg: Twist) -> None:
            self.latest_cmd_nav = (msg.linear.x, msg.linear.y, msg.angular.z)

        def _cmd_mon_cb(self, msg: Twist) -> None:
            self.latest_cmd_monitored = (msg.linear.x, msg.linear.y, msg.angular.z)

        def _cmd_safe_cb(self, msg: Twist) -> None:
            self.latest_cmd_safe = (msg.linear.x, msg.linear.y, msg.angular.z)
            spd = max(math.hypot(msg.linear.x, msg.linear.y), abs(msg.angular.z))
            self.cmd_safe_events.append((time.monotonic(), spd))

        def _cmd_final_cb(self, msg: Twist) -> None:
            self.latest_cmd_final = (msg.linear.x, msg.linear.y, msg.angular.z)
            if self.recording:
                self.cmd_final_count += 1
            spd = max(math.hypot(msg.linear.x, msg.linear.y), abs(msg.angular.z))
            self.cmd_final_events.append((time.monotonic(), spd))

        def _dyn_info_cb(self, msg: String) -> None:
            try:
                self.latest_dyn_info = json.loads(msg.data)
            except Exception:
                pass

        def _pred_cloud_cb(self, msg: PointCloud2) -> None:
            import struct
            npts = int(msg.width * msg.height)
            self.latest_pred_cloud_pts = max(0, npts - 180)
            self.latest_pred_cloud_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            min_d = 99.0
            if npts > 180 and msg.point_step >= 12 and len(msg.data) >= npts * msg.point_step:
                # clearing ring sits at ~4.2m; check inner obstacle projection points
                for idx in range(0, npts):
                    off = idx * msg.point_step
                    x, y, _ = struct.unpack_from('<fff', msg.data, off)
                    d = math.hypot(x, y)
                    if d < 3.8 and d < min_d:
                        min_d = d
            self.latest_pred_cloud_min_d = min_d

        def _costmap_cb(self, msg: OccupancyGrid) -> None:
            if not self.latest_dyn_poses or not msg.data:
                return
            res_m = msg.info.resolution
            ox = msg.info.origin.position.x
            oy = msg.info.origin.position.y
            w, h = int(msg.info.width), int(msg.info.height)
            max_c = 0
            for dx, dy, _ in self.latest_dyn_poses:
                gx = int((dx - ox) / res_m)
                gy = int((dy - oy) / res_m)
                for ix in range(max(0, gx - 2), min(w, gx + 3)):
                    for iy in range(max(0, gy - 2), min(h, gy + 3)):
                        c = int(msg.data[iy * w + ix])
                        if c > max_c:
                            max_c = c
            self.latest_costmap_obs_max_cost = max_c

        def _plan_cb(self, msg: Path) -> None:
            if not self.recording or not msg.poses:
                return
            pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
            self.latest_plan_pts = pts
            plen = compute_path_length(pts)
            self.latest_plan_len = plen
            if not self.segment_plan_captured and plen > 0.05:
                self.accumulated_plan_len += plen
                self.segment_plan_captured = True

        def _safety_cb(self, msg: String) -> None:
            if self.recording:
                self.safety_msg_count += 1
            try:
                data = json.loads(msg.data)
                self.safety_state = str(data.get('state', self.safety_state))
            except Exception:
                pass

        def _diag_cb(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
                self.latest_diag = data
                if self.recording:
                    self.diag_pause_max_count = max(
                        self.diag_pause_max_count, int(data.get('non_safety_pause_count', 0))
                    )
                    self.diag_pause_max_sec = max(
                        self.diag_pause_max_sec, float(data.get('total_pause_sec', 0.0))
                    )
                    plat = float(data.get('pipeline_latency_ms', 0.0))
                    if plat > 0.0:
                        self.pipeline_latencies.append(plat)
            except Exception:
                pass

        def _health_cb(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
                res = data.get('resources', {})
                cpu = res.get('cpu_percent')
                if self.recording and cpu is not None:
                    self.cpu_samples.append(float(cpu))
            except Exception:
                pass

    def _make_pose_stamped(node: BenchmarkObserver, g: Dict[str, Any]) -> PoseStamped:
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.header.stamp = node.get_clock().now().to_msg()
        ps.pose.position.x = float(g['x'])
        ps.pose.position.y = float(g['y'])
        ps.pose.position.z = 0.0
        qx, qy, qz, qw = yaw_to_quat(float(g.get('yaw', 0.0)))
        ps.pose.orientation.x = qx
        ps.pose.orientation.y = qy
        ps.pose.orientation.z = qz
        ps.pose.orientation.w = qw
        return ps

    def _spin_until(executor: SingleThreadedExecutor, node: BenchmarkObserver, pred, timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            if pred():
                return True
        return False

    def _send_goal_wait(
        executor: SingleThreadedExecutor,
        node: BenchmarkObserver,
        g: Dict[str, Any],
        timeout_sec: float,
    ) -> Tuple[bool, str]:
        node.segment_plan_captured = False
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = _make_pose_stamped(node, g)
        send_fut = node.nav_to_pose_client.send_goal_async(goal_msg)
        if not _spin_until(executor, node, lambda: send_fut.done(), 10.0):
            return False, 'GOAL_SEND_TIMEOUT'
        goal_handle = send_fut.result()
        if goal_handle is None or not goal_handle.accepted:
            return False, 'GOAL_REJECTED'
        res_fut = goal_handle.get_result_async()
        node.nav_active = True
        ok = _spin_until(executor, node, lambda: res_fut.done(), timeout_sec)
        node.nav_active = False
        if not ok:
            try:
                cancel_fut = goal_handle.cancel_goal_async()
                _spin_until(executor, node, lambda: cancel_fut.done(), 3.0)
            except Exception:
                pass
            return False, 'GOAL_TIMEOUT'
        status = res_fut.result().status
        return status == GoalStatus.STATUS_SUCCEEDED, f'STATUS_{status}'

    rclpy.init()
    node = BenchmarkObserver()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    extra_info: Dict[str, Any] = {}
    nav_success = False
    nav_status = 'INIT'
    t_wall_start = time.monotonic()

    try:
        # Wait for /ground_truth/odom, TF map->base_footprint, and Nav2 action server concurrently while spinning
        ready_timeout = max(60.0, startup_wait_sec + 40.0)
        all_ready = _spin_until(
            executor,
            node,
            lambda: (
                node.latest_gt is not None
                and node.nav_to_pose_client.server_is_ready()
                and node.tf_buffer.can_transform('map', 'base_footprint', rclpy.time.Time())
            ),
            ready_timeout,
        )
        if not all_ready:
            ready_odom = node.latest_gt is not None
            ready_nav = node.nav_to_pose_client.server_is_ready()
            ready_tf = node.tf_buffer.can_transform('map', 'base_footprint', rclpy.time.Time())
            raise RuntimeError(
                f'System failed to become ready within {ready_timeout:.1f}s '
                f'(odom={ready_odom}, nav={ready_nav}, tf={ready_tf})'
            )

        if pipeline == 'raw_nav2' and not reuse_running:
            _configure_raw_nav2_params()

        # Stabilize 1.5s before starting metric recording
        _spin_until(executor, node, lambda: False, 1.5)
        node.recording = True
        t_wall_start = time.monotonic()

        mode = str(run_cfg.get('mode', 'sequential_goals'))
        goals = list(run_cfg.get('goals', []))
        intrusion_cfg = run_cfg.get('sudden_intrusion', {})

        if mode == 'multi_goal_continuous' and node.nav_thru_client.wait_for_server(timeout_sec=5.0):
            node.segment_plan_captured = False
            goal_msg = NavigateThroughPoses.Goal()
            goal_msg.poses = [_make_pose_stamped(node, g) for g in goals]
            send_fut = node.nav_thru_client.send_goal_async(goal_msg)
            if not _spin_until(executor, node, lambda: send_fut.done(), 10.0):
                nav_success, nav_status = False, 'THRU_SEND_TIMEOUT'
            else:
                gh = send_fut.result()
                if gh is None or not gh.accepted:
                    nav_success, nav_status = False, 'THRU_REJECTED'
                else:
                    res_fut = gh.get_result_async()
                    node.nav_active = True
                    ok = _spin_until(executor, node, lambda: res_fut.done(), goal_timeout_sec)
                    node.nav_active = False
                    if ok and res_fut.result().status == GoalStatus.STATUS_SUCCEEDED:
                        nav_success, nav_status = True, 'SUCCEEDED'
                    else:
                        nav_success, nav_status = False, ('THRU_TIMEOUT' if not ok else f'STATUS_{res_fut.result().status}')

        elif mode == 'goal_preemption' and len(goals) >= 2:
            preempt_dist = float(run_cfg.get('preempt_after_dist_m', 1.35))
            node.segment_plan_captured = False
            g1 = NavigateToPose.Goal()
            g1.pose = _make_pose_stamped(node, goals[0])
            f1 = node.nav_to_pose_client.send_goal_async(g1)
            _spin_until(executor, node, lambda: f1.done(), 8.0)
            gh1 = f1.result()
            start_gt = node.latest_gt
            node.nav_active = True
            moved = _spin_until(
                executor,
                node,
                lambda: (
                    node.latest_gt is not None
                    and start_gt is not None
                    and math.hypot(node.latest_gt.x - start_gt.x, node.latest_gt.y - start_gt.y) >= preempt_dist
                ),
                30.0,
            )
            extra_info['preempt_triggered_after_move'] = moved
            # Preempt with Goal 2 mid-run
            node.segment_plan_captured = False
            ok2, st2 = _send_goal_wait(executor, node, goals[1], goal_timeout_sec)
            all_ok = ok2
            last_st = st2
            for g in goals[2:]:
                ok_n, st_n = _send_goal_wait(executor, node, g, goal_timeout_sec)
                all_ok = all_ok and ok_n
                last_st = st_n
            nav_success, nav_status = all_ok, ('SUCCEEDED' if all_ok else last_st)

        elif mode == 'fault_injection':
            lidar_limit = float(th.get('lidar_timeout_final_cmd_max_sec', 0.50))
            estop_limit = float(th.get('estop_final_cmd_max_sec', 0.15))
            loc_min_err = float(th.get('localization_anomaly_min_error_m', 1.0))
            loc_pos_tol = float(th.get('localization_recovery_pos_tol_m', 0.35))
            loc_yaw_tol = float(th.get('localization_recovery_yaw_tol_rad', 0.25))
            loc_timeout = float(th.get('localization_recovery_timeout_sec', 8.0))
            loc_hold = float(th.get('localization_recovery_hold_sec', 1.0))
            faults_cfg = run_cfg.get('faults', {})

            g0 = NavigateToPose.Goal()
            g0.pose = _make_pose_stamped(node, goals[0])
            f0 = node.nav_to_pose_client.send_goal_async(g0)
            _spin_until(executor, node, lambda: f0.done(), 8.0)
            gh0 = f0.result()
            node.nav_active = True

            # Wait until robot is actively moving on /cmd_vel and /ground_truth/odom
            _spin_until(
                executor,
                node,
                lambda: (
                    math.hypot(node.latest_gt_twist[0], node.latest_gt_twist[1]) > 0.10
                    and max(math.hypot(node.latest_cmd_final[0], node.latest_cmd_final[1]), abs(node.latest_cmd_final[2])) > 0.08
                ),
                15.0,
            )

            # 1) Lidar pause fault (SIGSTOP ONLY this run's lidar_processor_node)
            lidar_pids = _find_run_pids(run_id=run_id, root_pids=root_pids, cmd_substr='lidar_processor_node')
            extra_info['lidar_fault_pids_count'] = len(lidar_pids)
            t_scan_last = node.last_scan_mono
            t_fault = time.monotonic()
            for pid in lidar_pids:
                os.kill(int(pid), signal.SIGSTOP)
            stopped = _spin_until(
                executor,
                node,
                lambda: (
                    node.safety_state == 'SENSOR_TIMEOUT'
                    and max(math.hypot(node.latest_cmd_final[0], node.latest_cmd_final[1]), abs(node.latest_cmd_final[2])) <= 0.01
                ),
                2.5,
            )
            # Hold briefly to confirm 3-sample / 0.20s zero-cmd settle and scan gap
            _spin_until(executor, node, lambda: False, 0.30)
            scan_gap_sec = (time.monotonic() - t_scan_last) if t_scan_last > 0 else 0.0
            lidar_final_sec = first_sustained_below(
                node.cmd_final_events,
                threshold=float(th.get('cmd_zero_lin_eps_mps', 0.01)),
                min_samples=int(th.get('cmd_zero_min_samples', 3)),
                hold_sec=float(th.get('cmd_zero_hold_sec', 0.20)),
                t0=t_scan_last,
            )
            lidar_safe_sec = first_sustained_below(
                node.cmd_safe_events, 0.01, 3, 0.20, t_scan_last
            )
            for pid in lidar_pids:
                os.kill(int(pid), signal.SIGCONT)
            recovered_lidar = _spin_until(
                executor,
                node,
                lambda: node.safety_state in ('NORMAL', 'SLOWDOWN'),
                4.0,
            )
            extra_info['lidar_timeout_stop_sec'] = round(lidar_final_sec, 4) if lidar_final_sec is not None else None
            extra_info['lidar_timeout_final_cmd_sec'] = round(lidar_final_sec, 4) if lidar_final_sec is not None else None
            extra_info['lidar_timeout_safety_cmd_sec'] = round(lidar_safe_sec, 4) if lidar_safe_sec is not None else None
            extra_info['lidar_scan_gap_sec'] = round(scan_gap_sec, 4)
            extra_info['lidar_recovered'] = bool(recovered_lidar)
            extra_info['lidar_timeout_pass'] = bool(
                stopped and lidar_final_sec is not None and lidar_final_sec <= lidar_limit and recovered_lidar
            )

            # Wait briefly until motion resumes before testing E-stop
            _spin_until(
                executor,
                node,
                lambda: max(math.hypot(node.latest_cmd_final[0], node.latest_cmd_final[1]), abs(node.latest_cmd_final[2])) > 0.08,
                3.0,
            )

            # 2) E-stop service & release (measure on final /cmd_vel + zero reappearance)
            estop_pass = False
            estop_srv_ok = False
            estop_final_sec = None
            estop_reappeared = None
            rel_ok = False
            if node.estop_cli.wait_for_service(timeout_sec=3.0):
                t_es = time.monotonic()
                es_fut = node.estop_cli.call_async(Trigger.Request())
                _spin_until(executor, node, lambda: es_fut.done(), 2.0)
                estop_srv_ok = bool(es_fut.done() and es_fut.result() is not None and es_fut.result().success)
                es_stopped = _spin_until(
                    executor,
                    node,
                    lambda: (
                        node.safety_state == 'ESTOP'
                        and max(math.hypot(node.latest_cmd_final[0], node.latest_cmd_final[1]), abs(node.latest_cmd_final[2])) <= 0.01
                    ),
                    1.2,
                )
                # Hold 0.8s while ESTOP engaged to verify zero non-zero /cmd_vel reappearance
                _spin_until(executor, node, lambda: False, 0.80)
                estop_final_sec = first_sustained_below(
                    node.cmd_final_events,
                    threshold=float(th.get('cmd_zero_lin_eps_mps', 0.01)),
                    min_samples=int(th.get('cmd_zero_min_samples', 3)),
                    hold_sec=float(th.get('cmd_zero_hold_sec', 0.20)),
                    t0=t_es,
                )
                if estop_final_sec is not None:
                    tz_abs = t_es + estop_final_sec
                    estop_reappeared = any(v > 0.01 for t_ev, v in node.cmd_final_events if tz_abs <= t_ev <= t_es + 0.80)
                rel_fut = node.release_estop_cli.call_async(Trigger.Request())
                _spin_until(executor, node, lambda: rel_fut.done(), 2.0)
                rel_ok = _spin_until(executor, node, lambda: node.safety_state != 'ESTOP', 2.0)
                estop_pass = bool(
                    estop_srv_ok
                    and es_stopped
                    and estop_final_sec is not None
                    and estop_final_sec <= estop_limit
                    and estop_reappeared is False
                    and rel_ok
                )
            extra_info['estop_service_ok'] = estop_srv_ok
            extra_info['estop_stop_sec'] = round(estop_final_sec, 4) if estop_final_sec is not None else None
            extra_info['estop_final_cmd_sec'] = round(estop_final_sec, 4) if estop_final_sec is not None else None
            extra_info['estop_nonzero_reappeared'] = estop_reappeared
            extra_info['estop_recovered'] = bool(rel_ok)
            extra_info['estop_pass'] = estop_pass

            # 3) Localization anomaly injection & timed recovery verification
            loc_anom_pass = False
            loc_peak_err = None
            loc_action_taken = ''
            loc_rec_elapsed = None
            loc_stable_hold = False
            loc_post_max_err = None
            if node.latest_gt is not None:
                bad = PoseWithCovarianceStamped()
                bad.header.frame_id = 'map'
                bad.header.stamp = node.get_clock().now().to_msg()
                bad.pose.pose.position.x = node.latest_gt.x + float(faults_cfg.get('loc_anomaly_dx_m', 3.5))
                bad.pose.pose.position.y = node.latest_gt.y + float(faults_cfg.get('loc_anomaly_dy_m', 2.5))
                bad.pose.pose.orientation.w = 1.0
                node.initialpose_pub.publish(bad)

                def _cur_loc_err() -> Tuple[Optional[float], Optional[float]]:
                    if node.latest_gt is None or node.latest_est is None:
                        return None, None
                    pe = math.hypot(node.latest_est.x - node.latest_gt.x, node.latest_est.y - node.latest_gt.y)
                    ye = abs(math.atan2(math.sin(node.latest_est.yaw - node.latest_gt.yaw), math.cos(node.latest_est.yaw - node.latest_gt.yaw)))
                    return pe, ye

                t_inj = time.monotonic()
                peak = 0.0
                while time.monotonic() - t_inj < 2.2:
                    executor.spin_once(timeout_sec=0.05)
                    pe, _ = _cur_loc_err()
                    if pe is not None:
                        peak = max(peak, pe)
                    if peak >= loc_min_err and (time.monotonic() - t_inj) >= 0.8:
                        break
                loc_peak_err = round(peak, 4)

                # Check if self-recovered; if not, dispatch recovery initialpose and verify timed stabilization
                cur_pe, _ = _cur_loc_err()
                t_rec_start = time.monotonic()
                if cur_pe is not None and cur_pe <= loc_pos_tol:
                    loc_action_taken = 'amcl_self_converged'
                else:
                    loc_action_taken = 'reinit_initialpose_from_gt'
                    good = PoseWithCovarianceStamped()
                    good.header.frame_id = 'map'
                    good.header.stamp = node.get_clock().now().to_msg()
                    good.pose.pose.position.x = node.latest_gt.x
                    good.pose.pose.position.y = node.latest_gt.y
                    _, _, gz, gw = yaw_to_quat(node.latest_gt.yaw)
                    good.pose.pose.orientation.z = gz
                    good.pose.pose.orientation.w = gw
                    node.initialpose_pub.publish(good)
                    t_rec_start = time.monotonic()

                stable_since: Optional[float] = None
                first_ok_elapsed: Optional[float] = None
                post_max = 0.0
                while time.monotonic() - t_rec_start < loc_timeout:
                    executor.spin_once(timeout_sec=0.05)
                    now_r = time.monotonic()
                    pe, ye = _cur_loc_err()
                    if pe is None or ye is None:
                        continue
                    if pe <= loc_pos_tol and ye <= loc_yaw_tol:
                        if stable_since is None:
                            stable_since = now_r
                            first_ok_elapsed = now_r - t_rec_start
                            post_max = pe
                        else:
                            post_max = max(post_max, pe)
                        if (now_r - stable_since) >= loc_hold:
                            loc_stable_hold = True
                            loc_rec_elapsed = round(first_ok_elapsed, 4)
                            loc_post_max_err = round(post_max, 4)
                            break
                    else:
                        stable_since = None
                        first_ok_elapsed = None
                        post_max = 0.0

                loc_anom_pass = bool(
                    loc_peak_err is not None
                    and loc_peak_err >= loc_min_err
                    and loc_stable_hold
                    and loc_rec_elapsed is not None
                    and loc_rec_elapsed <= loc_timeout
                    and node.collision_tracker.episode_count == 0
                )
            extra_info['loc_anomaly_peak_err_m'] = loc_peak_err
            extra_info['loc_action_taken'] = loc_action_taken
            extra_info['loc_recovery_elapsed_sec'] = loc_rec_elapsed
            extra_info['loc_recovery_stable_hold'] = loc_stable_hold
            extra_info['loc_post_recovery_max_err_m'] = loc_post_max_err
            extra_info['localization_anomaly_pass'] = loc_anom_pass

            if gh0 is not None:
                try:
                    c_fut = gh0.cancel_goal_async()
                    _spin_until(executor, node, lambda: c_fut.done(), 2.0)
                except Exception:
                    pass
            node.nav_active = False
            nav_success = bool(extra_info['lidar_timeout_pass'] and estop_pass and loc_anom_pass)
            nav_status = 'FAULT_INJECTION_PASS' if nav_success else 'FAULT_INJECTION_FAIL'

        else:
            # Sequential goals (covers Scenario B and Scenario C dynamic avoidance)
            intrusion_cfg = run_cfg.get('sudden_intrusion', {})
            intrusion_enabled = bool(intrusion_cfg.get('enabled', False)) and not no_intrusion
            if bool(intrusion_cfg.get('enabled', False)):
                extra_info['sudden_intrusion_expected'] = not no_intrusion
            intrusion_done = False
            all_ok = True
            last_st = 'SUCCEEDED'
            for idx, g in enumerate(goals):
                if (
                    idx == 0
                    and intrusion_enabled
                    and not intrusion_done
                ):
                    node.segment_plan_captured = False
                    gm = NavigateToPose.Goal()
                    gm.pose = _make_pose_stamped(node, g)
                    sf = node.nav_to_pose_client.send_goal_async(gm)
                    _spin_until(executor, node, lambda: sf.done(), 8.0)
                    gh = sf.result()
                    if gh is None or not gh.accepted:
                        all_ok, last_st = False, 'GOAL_REJECTED'
                        break
                    rf = gh.get_result_async()
                    node.nav_active = True
                    trig_x = float(intrusion_cfg.get('trigger_x_min', 1.0))
                    _spin_until(
                        executor,
                        node,
                        lambda: rf.done() or (node.latest_gt is not None and node.latest_gt.x >= trig_x),
                        goal_timeout_sec * 0.5,
                    )
                    if not rf.done() and node.latest_gt is not None:
                        ent_name = str(intrusion_cfg.get('entity_name', 'dyn_obs_lateral'))
                        d_intr = float(intrusion_cfg.get('intrusion_distance_m', 1.35))
                        ix = node.latest_gt.x + d_intr * math.cos(node.latest_gt.yaw)
                        iy = node.latest_gt.y + d_intr * math.sin(node.latest_gt.yaw)
                        ent_idx = next((i for i, sp in enumerate(dyn_specs) if sp.get('name') == ent_name), 0)
                        obs_before = node.latest_dyn_poses[ent_idx] if len(node.latest_dyn_poses) > ent_idx else None
                        extra_info['intrusion_context'] = {
                            'entity': ent_name,
                            'trigger_sim_t': round(node.now_sec(), 4),
                            'robot_pose': [round(node.latest_gt.x, 4), round(node.latest_gt.y, 4), round(node.latest_gt.yaw, 4)],
                            'robot_twist': [round(v, 4) for v in node.latest_gt_twist],
                            'obs_before': [round(v, 4) for v in obs_before] if obs_before else None,
                            'placed_pose': [round(ix, 4), round(iy, 4)],
                            'intrusion_distance_m': d_intr,
                        }
                        ov_msg = String()
                        ov_msg.data = json.dumps({
                            'name': ent_name,
                            'x': ix,
                            'y': iy,
                            'z': 0.5,
                            'hold_sec': 1.8,
                        })
                        node.intrusion_pub.publish(ov_msg)
                        verified = _spin_until(
                            executor,
                            node,
                            lambda: (
                                len(node.latest_dyn_poses) > ent_idx
                                and math.hypot(node.latest_dyn_poses[ent_idx][0] - ix, node.latest_dyn_poses[ent_idx][1] - iy) <= 0.35
                            ),
                            1.0,
                        )
                        intrusion_done = True
                        extra_info['sudden_intrusion_injected'] = True
                        extra_info['sudden_intrusion_verified'] = bool(verified)
                    done = _spin_until(executor, node, lambda: rf.done(), goal_timeout_sec)
                    node.nav_active = False
                    if not done or rf.result().status != GoalStatus.STATUS_SUCCEEDED:
                        all_ok = False
                        last_st = 'GOAL_TIMEOUT' if not done else f'STATUS_{rf.result().status}'
                        break
                else:
                    ok, st = _send_goal_wait(executor, node, g, goal_timeout_sec)
                    if not ok:
                        all_ok, last_st = False, st
                        break
            nav_success, nav_status = all_ok, ('SUCCEEDED' if all_ok else last_st)

        elapsed_sec = time.monotonic() - t_wall_start
        node.recording = False

        actual_len = compute_path_length([(p.x, p.y) for p in node.gt_poses])
        planned_len = node.accumulated_plan_len if node.accumulated_plan_len > 0.0 else node.latest_plan_len
        path_ratio = (actual_len / planned_len) if planned_len > 1e-3 else 0.0

        loc_stats = compute_localization_metrics(node.gt_poses, node.est_poses)
        pause_cnt, pause_sec = detect_non_safety_pauses(node.motion_samples)
        pause_cats = categorize_pauses(node.motion_samples)
        smooth = compute_motion_smoothness(node.motion_samples)
        filt_smooth = compute_filtered_motion_smoothness(node.motion_samples)
        cte_stats = compute_cross_track_error(node.gt_poses, node.latest_plan_pts)
        obs_lat_ms = compute_obstacle_response_latency_ms(node.timing_samples)
        plat_ms = (
            sum(node.pipeline_latencies) / len(node.pipeline_latencies)
            if node.pipeline_latencies
            else None
        )

        dyn_avoid_ok: Optional[bool] = None
        if bool(run_cfg.get('dynamic_obstacles', False)):
            dyn_avoid_ok = bool(nav_success and node.collision_tracker.episode_count == 0)

        cpu_mean = (sum(node.cpu_samples) / len(node.cpu_samples)) if node.cpu_samples else None
        cpu_max = max(node.cpu_samples) if node.cpu_samples else None
        rss_mean = (sum(node.rss_samples) / len(node.rss_samples)) if node.rss_samples else None
        rss_max = max(node.rss_samples) if node.rss_samples else None

        min_clr = node.collision_tracker.min_clearance_m
        if not math.isfinite(min_clr):
            min_clr = 999.0

        extra_info['run_id'] = run_id
        extra_info['phase_offset_sec'] = phase_offset_sec
        extra_info['enabled_obstacles'] = enabled_obstacles
        extra_info['odom_noise'] = odom_noise
        extra_info['sample_counts'] = {
            'gt_poses': len(node.gt_poses),
            'scans': node.scan_count,
            'cmd_final': node.cmd_final_count,
            'safety_msgs': node.safety_msg_count,
            'est_poses': len(node.est_poses),
            'dyn_obs_gt': node.dyn_obs_gt_count,
        }
        extra_info['smoothness_analysis'] = {
            **filt_smooth,
            'cte_mean_m': round(cte_stats['cte_mean_m'], 4),
            'cte_max_m': round(cte_stats['cte_max_m'], 4),
            **pause_cats,
        }

        if trace_dir:
            os.makedirs(trace_dir, exist_ok=True)
            tpath = os.path.join(trace_dir, f'{scenario_key}_trial{trial_index}_{run_id}_timeline.json')
            with open(tpath, 'w', encoding='utf-8') as tf:
                json.dump({'run_id': run_id, 'scenario': scenario_key, 'extra': extra_info, 'timeline': node.timeline_rows}, tf)
            extra_info['timeline_path'] = tpath

        trial_obj = TrialMetrics(
            scenario=scenario_key,
            trial_index=trial_index,
            world=world,
            planner=planner,
            controller=controller,
            localization_mode=localization_mode,
            pipeline=pipeline,
            sim_mode=sim_mode,
            nav_success=nav_success,
            nav_status=nav_status,
            elapsed_sec=round(elapsed_sec, 3),
            ground_truth_collision_count=node.collision_tracker.episode_count,
            collision_samples=node.collision_tracker.colliding_samples,
            min_clearance_m=round(min_clr, 4),
            colliding_obstacles=list(node.collision_tracker.obstacles_hit),
            planned_path_length_m=round(planned_len, 4),
            actual_path_length_m=round(actual_len, 4),
            path_efficiency_ratio=round(path_ratio, 4),
            localization_pos_rmse_m=round(loc_stats['pos_rmse_m'], 4),
            localization_pos_mean_m=round(loc_stats['pos_mean_m'], 4),
            localization_pos_max_m=round(loc_stats['pos_max_m'], 4),
            localization_yaw_rmse_rad=round(loc_stats['yaw_rmse_rad'], 4),
            non_safety_pause_count=pause_cnt,
            total_pause_sec=round(pause_sec, 3),
            diag_pause_count=node.diag_pause_max_count,
            diag_pause_sec=round(node.diag_pause_max_sec, 3),
            mean_speed_mps=round(smooth['mean_speed_mps'], 4),
            max_speed_mps=round(smooth['max_speed_mps'], 4),
            mean_accel_mps2=round(smooth['mean_accel_mps2'], 4),
            max_accel_mps2=round(smooth['max_accel_mps2'], 4),
            rms_jerk_mps3=round(smooth['rms_jerk_mps3'], 4),
            peak_jerk_mps3=round(smooth['peak_jerk_mps3'], 4),
            rms_angular_jerk_rps3=round(smooth['rms_angular_jerk_rps3'], 4),
            obstacle_to_cmd_latency_ms=round(obs_lat_ms, 2) if obs_lat_ms is not None else None,
            pipeline_latency_ms=round(plat_ms, 2) if plat_ms is not None else None,
            dynamic_avoidance_success=dyn_avoid_ok,
            cpu_percent_mean=round(cpu_mean, 2) if cpu_mean is not None else None,
            cpu_percent_max=round(cpu_max, 2) if cpu_max is not None else None,
            rss_memory_mb_mean=round(rss_mean, 2) if rss_mean is not None else None,
            rss_memory_mb_max=round(rss_max, 2) if rss_max is not None else None,
            extra=extra_info,
        )
        verdicts = evaluate_trial_acceptance(
            trial_obj,
            thresholds=th,
            dynamic_expected=bool(run_cfg.get('dynamic_obstacles', False)),
            fault_expected=(mode == 'fault_injection'),
            intrusion_expected=bool(intrusion_cfg.get('enabled', False) and not no_intrusion),
        )
        trial_obj.verdicts = verdicts
        trial_obj.overall_pass = bool(verdicts['overall_pass'])
        return trial_obj
    finally:
        try:
            executor.remove_node(node)
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
        if not reuse_running:
            terminate_launch_process(nav_launch_proc, run_id=run_id, root_pids=root_pids)
            terminate_launch_process(launch_proc, run_id=run_id, root_pids=root_pids)


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Go2 EDU automated Gazebo benchmark runner.')
    parser.add_argument('--scenario', '--scenarios', dest='scenario', default='A', help='Scenario key A, B, B_static, B_narrow, C, D, E, or all.')
    parser.add_argument('--sub-run', default='', help='Optional sub-run key inside scenario (e.g. static_obstacles or narrow_passage for B).')
    parser.add_argument('--trials', type=int, default=1, help='Number of repeatability trials per scenario (e.g. 10).')
    parser.add_argument('--planner', default='smac2d', choices=['navfn', 'smac2d'])
    parser.add_argument('--controller', default='mppi_omni', choices=['mppi_omni', 'mppi_diff', 'rpp'])
    parser.add_argument('--localization-mode', default='amcl', choices=['amcl', 'slam_toolbox'])
    parser.add_argument('--pipeline', default='optimized', choices=['optimized', 'raw_nav2'])
    parser.add_argument('--sim-mode', default='quadruped', choices=['quadruped', 'kinematic'])
    parser.add_argument('--ws-dir', default='', help='Workspace root override.')
    parser.add_argument('--output-dir', default='', help='Directory to store raw JSON & CSV results.')
    parser.add_argument('--tag', default='benchmark', help='Output filename prefix.')
    parser.add_argument('--reuse-running', action='store_true', help='Attach to already running ROS 2/Gazebo instance.')
    parser.add_argument('--goal-timeout', type=float, default=0.0, help='Override goal timeout (sec).')
    parser.add_argument('--phase-offset-sec', type=float, default=0.0, help='Dynamic obstacle phase offset (sec).')
    parser.add_argument('--enabled-obstacles', default='', help='Comma-separated dynamic obstacles to enable.')
    parser.add_argument('--odom-noise', action='store_true', help='Enable odometry noise/drift in state_adapter.')
    parser.add_argument('--trace-dir', default='', help='Directory to store unified high-rate timeline JSON.')
    parser.add_argument('--no-intrusion', action='store_true', help='Disable sudden intrusion in dynamic scenario.')
    parser.add_argument('--evaluate-json', default='', help='Evaluate acceptance verdicts on an existing results JSON and exit non-zero on failure.')
    return parser.parse_args(argv)


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = parse_args(argv)
    paths = resolve_ws_paths(args.ws_dir or None)
    th = load_acceptance_thresholds(paths.get('thresholds_yaml'))

    if args.evaluate_json:
        with open(args.evaluate_json, 'r', encoding='utf-8') as f:
            raw = json.load(f)
        trials_raw = raw.get('trials', [])
        eval_results = []
        all_ok = len(trials_raw) > 0
        for td in trials_raw:
            v = evaluate_trial_acceptance(td, thresholds=th)
            eval_results.append({'scenario': td.get('scenario'), 'trial_index': td.get('trial_index'), **v})
            if not v['overall_pass']:
                all_ok = False
        out_dir = args.output_dir or os.path.dirname(os.path.abspath(args.evaluate_json))
        os.makedirs(out_dir, exist_ok=True)
        ev_out = os.path.join(out_dir, f"{args.tag}_evaluated_{time.strftime('%Y%m%d_%H%M%S')}.json")
        with open(ev_out, 'w', encoding='utf-8') as f:
            json.dump({'source': args.evaluate_json, 'all_passed': all_ok, 'verdicts': eval_results}, f, indent=2)
        print(json.dumps({'evaluated_path': ev_out, 'all_passed': all_ok, 'verdicts': eval_results}, indent=2))
        return 0 if all_ok else 1

    cfg = load_scenarios_config(paths['scenarios_yaml'])
    defaults = cfg.get('defaults', {})
    scenarios = cfg.get('scenarios', {})

    if args.scenario.lower() == 'all':
        raw_keys = ['A', 'B', 'C', 'D', 'E']
    else:
        raw_keys = [k.strip().upper() for k in args.scenario.split(',') if k.strip()]

    # Expand B into both static_obstacles and narrow_passage unless --sub-run specified
    run_specs: List[Tuple[str, str, str]] = []  # (scenario_key, sub_run, label)
    for rk in raw_keys:
        if rk in ('B_STATIC', 'B_STATIC_OBSTACLES'):
            run_specs.append(('B', 'static_obstacles', 'B_static_obstacles'))
        elif rk in ('B_NARROW', 'B_NARROW_PASSAGE'):
            run_specs.append(('B', 'narrow_passage', 'B_narrow_passage'))
        elif rk == 'B' and not args.sub_run and 'sub_runs' in scenarios.get('B', {}):
            for sr_key in ('static_obstacles', 'narrow_passage'):
                if sr_key in scenarios['B']['sub_runs']:
                    run_specs.append(('B', sr_key, f'B_{sr_key}'))
        else:
            lbl = f'{rk}_{args.sub_run}' if (args.sub_run and 'sub_runs' in scenarios.get(rk, {}) and args.sub_run in scenarios[rk]['sub_runs']) else rk
            run_specs.append((rk, args.sub_run, lbl))

    out_dir = args.output_dir or paths['results_dir']
    os.makedirs(out_dir, exist_ok=True)

    all_trials: List[TrialMetrics] = []
    for skey, sub_key, label in run_specs:
        if skey not in scenarios:
            raise KeyError(f"Unknown scenario '{skey}'. Expected one of {list(scenarios.keys())}")
        scfg = dict(scenarios[skey])
        if sub_key and 'sub_runs' in scfg and sub_key in scfg['sub_runs']:
            scfg.update(scfg['sub_runs'][sub_key])

        startup_wait = float(scfg.get('startup_wait_sec', defaults.get('startup_wait_sec', 16.0)))
        goal_timeout = (
            args.goal_timeout
            if args.goal_timeout > 0.0
            else float(scfg.get('goal_timeout_sec', defaults.get('goal_timeout_sec', 90.0)))
        )

        for t_idx in range(1, max(1, args.trials) + 1):
            print(
                f'[BENCH] Running scenario={label} trial={t_idx}/{args.trials} '
                f'planner={args.planner} controller={args.controller} '
                f'loc={args.localization_mode} pipeline={args.pipeline} sim_mode={args.sim_mode}',
                flush=True,
            )
            trial_res = _run_ros_trial(
                scenario_key=label,
                run_cfg=scfg,
                trial_index=t_idx,
                paths=paths,
                planner=args.planner,
                controller=args.controller,
                localization_mode=args.localization_mode,
                pipeline=args.pipeline,
                sim_mode=args.sim_mode,
                reuse_running=args.reuse_running,
                startup_wait_sec=startup_wait,
                goal_timeout_sec=goal_timeout,
                phase_offset_sec=args.phase_offset_sec,
                enabled_obstacles=args.enabled_obstacles,
                odom_noise=args.odom_noise,
                trace_dir=args.trace_dir,
                no_intrusion=args.no_intrusion,
                thresholds=th,
            )
            all_trials.append(trial_res)
            print(
                f'[BENCH] Done scenario={label} trial={t_idx}: '
                f'overall_pass={trial_res.overall_pass}, nav={trial_res.nav_success} ({trial_res.nav_status}), '
                f'collisions={trial_res.ground_truth_collision_count}, min_clr={trial_res.min_clearance_m}m, '
                f'pauses={trial_res.non_safety_pause_count} ({trial_res.total_pause_sec}s)',
                flush=True,
            )

    stamp = time.strftime('%Y%m%d_%H%M%S')
    base_name = f'{args.tag}_{args.planner}_{args.controller}_{args.localization_mode}_{args.pipeline}_{stamp}'
    json_path = write_results_json(
        os.path.join(out_dir, f'{base_name}.json'),
        all_trials,
        metadata={
            'timestamp': stamp,
            'scenarios': [lbl for _, _, lbl in run_specs],
            'trials_per_scenario': args.trials,
            'planner': args.planner,
            'controller': args.controller,
            'localization_mode': args.localization_mode,
            'pipeline': args.pipeline,
            'sim_mode': args.sim_mode,
            'thresholds_source': th.get('_source_path', ''),
        },
    )
    csv_path = write_results_csv(os.path.join(out_dir, f'{base_name}.csv'), all_trials)
    summary = summarize_trials(all_trials)
    print(f'[BENCH] Saved JSON: {json_path}')
    print(f'[BENCH] Saved CSV : {csv_path}')
    print(json.dumps(summary, indent=2))
    all_passed = len(all_trials) > 0 and all(t.overall_pass for t in all_trials)
    return 0 if all_passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
