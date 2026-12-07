#!/usr/bin/env python3
"""Deterministic dynamic obstacle motion manager for Go2 EDU Gazebo worlds."""

import json
import math
import os
from typing import Dict, List, Optional, Tuple

import yaml
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseArray
from std_msgs.msg import String
from gazebo_msgs.msg import EntityState
from gazebo_msgs.srv import SetEntityState

try:
    from ament_index_python.packages import get_package_share_directory
except ImportError:  # pragma: no cover - unit test fallback without ament_index
    get_package_share_directory = None


def default_obstacles_yaml_path() -> str:
    """Resolve the default dynamic_obstacles.yaml path from package share or source tree."""
    if get_package_share_directory is not None:
        try:
            share_dir = get_package_share_directory('go2edu_gazebo')
            candidate = os.path.join(share_dir, 'config', 'dynamic_obstacles.yaml')
            if os.path.isfile(candidate):
                return candidate
        except Exception:
            pass
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.normpath(os.path.join(here, '..', 'config', 'dynamic_obstacles.yaml'))


def load_obstacle_specs(yaml_path: str) -> Dict:
    """Load obstacle configuration dictionary from YAML."""
    with open(yaml_path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    if 'obstacles' not in data or not isinstance(data['obstacles'], list):
        raise ValueError(f'Invalid dynamic obstacles YAML (missing obstacles list): {yaml_path}')
    return data


def compute_obstacle_pose(
    spec: Dict, t_sec: float
) -> Tuple[float, float, float, float, float, float]:
    """Compute deterministic (x, y, z, vx, vy, yaw) at time t_sec."""
    cx, cy = float(spec['center'][0]), float(spec['center'][1])
    ax, ay = float(spec['amplitude'][0]), float(spec['amplitude'][1])
    z = float(spec.get('z', 0.5))
    period = float(spec['period'])
    phase = float(spec.get('phase', 0.0))

    if period <= 0.0:
        raise ValueError(f"Obstacle '{spec.get('name')}' period must be > 0, got {period}")

    omega = 2.0 * math.pi / period
    arg = omega * t_sec + phase
    s = math.sin(arg)
    c = math.cos(arg)

    x = cx + ax * s
    y = cy + ay * s
    vx = ax * omega * c
    vy = ay * omega * c
    yaw = math.atan2(vy, vx) if (abs(vx) > 1e-6 or abs(vy) > 1e-6) else 0.0
    return x, y, z, vx, vy, yaw


def build_pose_array(
    specs: List[Dict], t_sec: float, stamp, frame_id: str = 'world'
) -> PoseArray:
    """Build a geometry_msgs/PoseArray for all dynamic obstacles at time t_sec."""
    msg = PoseArray()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    for spec in specs:
        x, y, z, _, _, yaw = compute_obstacle_pose(spec, t_sec)
        pose = Pose()
        pose.position.x = x
        pose.position.y = y
        pose.position.z = z
        pose.orientation.z = math.sin(0.5 * yaw)
        pose.orientation.w = math.cos(0.5 * yaw)
        msg.poses.append(pose)
    return msg


class DynamicObstacleManager(Node):
    """Moves named Gazebo dynamic obstacles along scripted paths and publishes ground truth."""

    def __init__(self):
        super().__init__('dynamic_obstacle_manager')

        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('service_name', '/gazebo/set_entity_state')
        self.declare_parameter('gt_topic', '/go2edu/sim/obstacles_gt')
        self.declare_parameter('obstacles_yaml', '')
        self.declare_parameter('phase_offset_sec', 0.0)
        self.declare_parameter('enabled_obstacles', '')

        yaml_param = str(self.get_parameter('obstacles_yaml').value).strip()
        yaml_path = yaml_param if yaml_param else default_obstacles_yaml_path()
        cfg = load_obstacle_specs(yaml_path)

        self.specs: List[Dict] = cfg['obstacles']
        self.rate_hz = float(self.get_parameter('rate_hz').value or cfg.get('rate_hz', 20.0))
        self.service_name = str(
            self.get_parameter('service_name').value or cfg.get('service_name', '/gazebo/set_entity_state')
        )
        self.gt_topic = str(
            self.get_parameter('gt_topic').value or cfg.get('gt_topic', '/go2edu/sim/obstacles_gt')
        )
        self.phase_offset_sec = float(self.get_parameter('phase_offset_sec').value or 0.0)
        raw_enabled = str(self.get_parameter('enabled_obstacles').value or '').strip()
        parsed_en = {tok.strip() for tok in raw_enabled.split(',') if tok.strip()}
        self.enabled_obstacles = set() if ('all' in parsed_en) else parsed_en
        self._overrides: Dict[str, Tuple[float, float, float, float]] = {}

        self.gt_pub = self.create_publisher(PoseArray, self.gt_topic, 10)
        self.create_subscription(String, '/go2edu/sim/intrusion_override', self._override_cb, 10)
        self.cli = self.create_client(SetEntityState, self.service_name)
        self._fallback_cli = (
            self.create_client(SetEntityState, '/set_entity_state')
            if self.service_name != '/set_entity_state'
            else None
        )
        self._active_cli = self.cli
        self._pending_futures: Dict[str, object] = {}
        self._start_ns: Optional[int] = None
        self._logged_ready = False

        period_sec = 1.0 / max(1.0, self.rate_hz)
        self.timer = self.create_timer(period_sec, self._on_timer)
        self.get_logger().info(
            f'DynamicObstacleManager initialized with {len(self.specs)} obstacles '
            f'from {yaml_path} -> service={self.service_name}, gt_topic={self.gt_topic}'
        )

    def _override_cb(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
            name = str(d.get('name', '')).strip()
            if not name:
                return
            hold_sec = float(d.get('hold_sec', 1.8))
            now = self.get_clock().now()
            until_sec = (now.nanoseconds * 1e-9) + max(0.0, hold_sec)
            self._overrides[name] = (
                float(d['x']),
                float(d['y']),
                float(d.get('z', 0.5)),
                until_sec,
            )
            self.get_logger().info(f"Intrusion override active for {name} -> ({d['x']:.2f}, {d['y']:.2f}) for {hold_sec:.2f}s")
        except Exception:
            pass

    def _effective_pose(self, spec: Dict, t_sec: float, now_sec: float) -> Tuple[float, float, float, float, float, float]:
        name = str(spec['name'])
        if self.enabled_obstacles and name not in self.enabled_obstacles:
            return 50.0, 50.0, float(spec.get('z', 0.5)), 0.0, 0.0, 0.0
        ov = self._overrides.get(name)
        if ov is not None:
            ox, oy, oz, until_sec = ov
            if now_sec <= until_sec:
                return ox, oy, oz, 0.0, 0.0, 0.0
            self._overrides.pop(name, None)
        return compute_obstacle_pose(spec, t_sec + self.phase_offset_sec)

    def _select_service_client(self) -> bool:
        if self._active_cli.service_is_ready():
            return True
        if self.cli.service_is_ready():
            self._active_cli = self.cli
            return True
        if self._fallback_cli is not None and self._fallback_cli.service_is_ready():
            self._active_cli = self._fallback_cli
            self.get_logger().info('Switched SetEntityState client to /set_entity_state')
            return True
        return False

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        if now_ns <= 0:
            return
        if self._start_ns is None:
            self._start_ns = now_ns
        t_sec = (now_ns - self._start_ns) * 1e-9
        now_sec = now_ns * 1e-9

        pose_array = PoseArray()
        pose_array.header.stamp = now.to_msg()
        pose_array.header.frame_id = 'world'
        eff_states = []
        for spec in self.specs:
            x, y, z, vx, vy, yaw = self._effective_pose(spec, t_sec, now_sec)
            eff_states.append((spec, x, y, z, vx, vy, yaw))
            pose = Pose()
            pose.position.x = x
            pose.position.y = y
            pose.position.z = z
            pose.orientation.z = math.sin(0.5 * yaw)
            pose.orientation.w = math.cos(0.5 * yaw)
            pose_array.poses.append(pose)
        self.gt_pub.publish(pose_array)

        if not self._select_service_client():
            return
        if not self._logged_ready:
            self._logged_ready = True
            self.get_logger().info('Connected to Gazebo SetEntityState service.')

        for spec, x, y, z, vx, vy, yaw in eff_states:
            name = str(spec['name'])
            prev_future = self._pending_futures.get(name)
            if prev_future is not None and not prev_future.done():
                continue

            req = SetEntityState.Request()
            state = EntityState()
            state.name = name
            state.reference_frame = 'world'
            state.pose.position.x = x
            state.pose.position.y = y
            state.pose.position.z = z
            state.pose.orientation.z = math.sin(0.5 * yaw)
            state.pose.orientation.w = math.cos(0.5 * yaw)
            state.twist.linear.x = vx
            state.twist.linear.y = vy
            req.state = state
            self._pending_futures[name] = self._active_cli.call_async(req)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DynamicObstacleManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
