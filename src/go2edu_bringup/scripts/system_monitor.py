#!/usr/bin/env python3
"""System health monitor node for Go2 EDU.

Publishes JSON health telemetry on /go2edu/health/system covering:
  - Node liveness (discovered ROS 2 nodes vs expected core nodes)
  - Topic Hz & stamp latency (ms)
  - TF chain availability & transform age
  - Host/WSL2 CPU and RAM utilization from /proc/stat & /proc/meminfo
"""

from __future__ import annotations

from collections import deque
import json
import os
import time
from typing import Deque, Dict, List, Optional, Tuple


CORE_EXPECTED_NODES = (
    'robot_state_publisher',
    'state_adapter_node',
    'lidar_processor_node',
    'dynamic_obstacle_tracker_node',
    'safety_arbiter_node',
    'sport_bridge_node',
    'go2edu_motion_adapter',
)

NAV_OPTIONAL_NODES = (
    'slam_toolbox',
    'amcl',
    'map_server',
    'controller_server',
    'planner_server',
    'bt_navigator',
    'behavior_server',
    'velocity_smoother',
    'collision_monitor',
)


def parse_proc_stat(stat_text: str) -> Optional[Tuple[int, int]]:
    """Return (idle_ticks, total_ticks) from the aggregate cpu line in /proc/stat."""
    for line in stat_text.splitlines():
        if line.startswith('cpu '):
            parts = line.split()[1:]
            vals = [int(p) for p in parts]
            if len(vals) < 4:
                return None
            idle = vals[3] + (vals[4] if len(vals) > 4 else 0)
            total = sum(vals)
            return idle, total
    return None


def compute_cpu_percent(
    prev_sample: Optional[Tuple[int, int]],
    curr_sample: Optional[Tuple[int, int]],
) -> Optional[float]:
    """Compute aggregate CPU utilization % between two /proc/stat samples."""
    if prev_sample is None or curr_sample is None:
        return None
    d_idle = curr_sample[0] - prev_sample[0]
    d_total = curr_sample[1] - prev_sample[1]
    if d_total <= 0:
        return 0.0
    busy = max(0, d_total - d_idle)
    return round(100.0 * busy / float(d_total), 2)


def parse_meminfo(meminfo_text: str) -> Dict[str, float]:
    """Parse MemTotal and MemAvailable (kB -> MB) from /proc/meminfo."""
    parsed: Dict[str, int] = {}
    for line in meminfo_text.splitlines():
        if ':' not in line:
            continue
        key, rest = line.split(':', 1)
        tokens = rest.strip().split()
        if tokens:
            try:
                parsed[key.strip()] = int(tokens[0])
            except ValueError:
                pass
    total_kb = parsed.get('MemTotal', 0)
    avail_kb = parsed.get('MemAvailable', parsed.get('MemFree', 0))
    used_kb = max(0, total_kb - avail_kb)
    used_pct = round(100.0 * used_kb / float(total_kb), 2) if total_kb > 0 else 0.0
    return {
        'total_mb': round(total_kb / 1024.0, 1),
        'available_mb': round(avail_kb / 1024.0, 1),
        'used_mb': round(used_kb / 1024.0, 1),
        'used_pct': used_pct,
    }


class TopicRateTracker:
    """Tracks message arrival timestamps (wall seconds) and stamp ages (ms) over a sliding window."""

    def __init__(self, window_sec: float = 3.0) -> None:
        self.window_sec = max(0.5, float(window_sec))
        self.arrival_times: Deque[float] = deque()
        self.last_latency_ms: Optional[float] = None
        self.total_count: int = 0

    def record(self, arrival_sec: float, stamp_latency_ms: Optional[float] = None) -> None:
        self.total_count += 1
        self.arrival_times.append(arrival_sec)
        self.last_latency_ms = stamp_latency_ms
        self._prune(arrival_sec)

    def _prune(self, now_sec: float) -> None:
        cutoff = now_sec - self.window_sec
        while self.arrival_times and self.arrival_times[0] < cutoff:
            self.arrival_times.popleft()

    def summary(self, now_sec: float) -> Dict[str, object]:
        self._prune(now_sec)
        n = len(self.arrival_times)
        if n == 0:
            hz = 0.0
            age_sec = None
        else:
            span = max(self.window_sec, now_sec - self.arrival_times[0]) if n > 1 else self.window_sec
            hz = round(n / span, 2) if n > 1 else round(1.0 / self.window_sec, 2)
            age_sec = round(max(0.0, now_sec - self.arrival_times[-1]), 3)
        return {
            'hz': hz,
            'count': self.total_count,
            'age_sec': age_sec,
            'latency_ms': round(self.last_latency_ms, 2) if self.last_latency_ms is not None else None,
        }


def run_node() -> None:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import String
    import tf2_ros

    class SystemMonitorNode(Node):
        def __init__(self) -> None:
            super().__init__('system_monitor')
            self.declare_parameter('publish_rate_hz', 1.0)
            self.declare_parameter('health_topic', '/go2edu/health/system')
            self.declare_parameter('window_sec', 3.0)

            rate_hz = max(0.2, float(self.get_parameter('publish_rate_hz').value))
            health_topic = str(self.get_parameter('health_topic').value)
            window_sec = float(self.get_parameter('window_sec').value)

            self.health_pub = self.create_publisher(String, health_topic, 10)
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

            self._prev_cpu: Optional[Tuple[int, int]] = self._read_cpu_sample()
            self._trackers: Dict[str, TopicRateTracker] = {
                '/scan': TopicRateTracker(window_sec),
                '/odom': TopicRateTracker(window_sec),
                '/ground_truth/odom': TopicRateTracker(window_sec),
                '/imu/data': TopicRateTracker(window_sec),
                '/go2edu/safety/status': TopicRateTracker(window_sec),
                '/go2edu/motion/diagnostics': TopicRateTracker(window_sec),
                '/cmd_vel_monitored': TopicRateTracker(window_sec),
                '/cmd_vel_safe': TopicRateTracker(window_sec),
            }

            reliable_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            best_effort_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )

            self.create_subscription(LaserScan, '/scan', self._make_stamped_cb('/scan'), reliable_qos)
            self.create_subscription(Odometry, '/odom', self._make_stamped_cb('/odom'), reliable_qos)
            self.create_subscription(
                Odometry, '/ground_truth/odom', self._make_stamped_cb('/ground_truth/odom'), reliable_qos
            )
            self.create_subscription(Imu, '/imu/data', self._make_stamped_cb('/imu/data'), best_effort_qos)
            self.create_subscription(String, '/go2edu/safety/status', self._make_plain_cb('/go2edu/safety/status'), reliable_qos)
            self.create_subscription(
                String, '/go2edu/motion/diagnostics', self._make_plain_cb('/go2edu/motion/diagnostics'), reliable_qos
            )
            self.create_subscription(Twist, '/cmd_vel_monitored', self._make_plain_cb('/cmd_vel_monitored'), reliable_qos)
            self.create_subscription(Twist, '/cmd_vel_safe', self._make_plain_cb('/cmd_vel_safe'), reliable_qos)

            self.timer = self.create_timer(1.0 / rate_hz, self._publish_health)
            self.get_logger().info(f'system_monitor publishing health JSON on {health_topic} at {rate_hz:.1f} Hz')

        def _now_sim_sec(self) -> float:
            return self.get_clock().now().nanoseconds * 1e-9

        def _make_stamped_cb(self, topic: str):
            def _cb(msg) -> None:
                now_wall = time.monotonic()
                now_ros = self._now_sim_sec()
                stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
                latency_ms = max(0.0, (now_ros - stamp_sec) * 1000.0) if stamp_sec > 0.0 and now_ros > 0.0 else None
                self._trackers[topic].record(now_wall, latency_ms)
            return _cb

        def _make_plain_cb(self, topic: str):
            def _cb(_msg) -> None:
                self._trackers[topic].record(time.monotonic(), None)
            return _cb

        @staticmethod
        def _read_cpu_sample() -> Optional[Tuple[int, int]]:
            try:
                with open('/proc/stat', 'r', encoding='utf-8') as f:
                    return parse_proc_stat(f.read())
            except OSError:
                return None

        @staticmethod
        def _read_meminfo() -> Dict[str, float]:
            try:
                with open('/proc/meminfo', 'r', encoding='utf-8') as f:
                    return parse_meminfo(f.read())
            except OSError:
                return {}

        def _check_tf_pair(self, target: str, source: str) -> Dict[str, object]:
            try:
                ok = self.tf_buffer.can_transform(target, source, rclpy.time.Time())
                if not ok:
                    return {'ok': False, 'age_ms': None}
                tf_msg = self.tf_buffer.lookup_transform(target, source, rclpy.time.Time())
                stamp_sec = float(tf_msg.header.stamp.sec) + float(tf_msg.header.stamp.nanosec) * 1e-9
                now_ros = self._now_sim_sec()
                age_ms = round(max(0.0, (now_ros - stamp_sec) * 1000.0), 2) if stamp_sec > 0.0 and now_ros > 0.0 else 0.0
                return {'ok': True, 'age_ms': age_ms}
            except Exception as exc:
                return {'ok': False, 'age_ms': None, 'error': str(exc)}

        def _publish_health(self) -> None:
            now_wall = time.monotonic()
            discovered = sorted({name for name, _ns in self.get_node_names_and_namespaces()})
            core_liveness = {n: (n in discovered) for n in CORE_EXPECTED_NODES}
            nav_liveness = {n: (n in discovered) for n in NAV_OPTIONAL_NODES if n in discovered}

            curr_cpu = self._read_cpu_sample()
            cpu_pct = compute_cpu_percent(self._prev_cpu, curr_cpu)
            self._prev_cpu = curr_cpu

            mem = self._read_meminfo()
            tf_health = {
                'odom_to_base_footprint': self._check_tf_pair('odom', 'base_footprint'),
                'base_footprint_to_base': self._check_tf_pair('base_footprint', 'base'),
                'base_to_lidar': self._check_tf_pair('base', 'lidar'),
                'map_to_odom': self._check_tf_pair('map', 'odom'),
            }

            topics = {topic: tracker.summary(now_wall) for topic, tracker in self._trackers.items()}

            core_ok = all(core_liveness.values())
            tf_core_ok = (
                tf_health['odom_to_base_footprint']['ok']
                and tf_health['base_footprint_to_base']['ok']
                and tf_health['base_to_lidar']['ok']
            )
            sensors_ok = topics['/scan']['hz'] > 0.0 and topics['/odom']['hz'] > 0.0

            payload = {
                'stamp_sec': round(self._now_sim_sec(), 3),
                'pid': os.getpid(),
                'status': 'OK' if (core_ok and tf_core_ok and sensors_ok) else 'DEGRADED',
                'nodes': {
                    'total_discovered': len(discovered),
                    'core': core_liveness,
                    'nav_active': nav_liveness,
                },
                'topics': topics,
                'tf': tf_health,
                'resources': {
                    'cpu_percent': cpu_pct,
                    'memory': mem,
                },
            }

            msg = String()
            msg.data = json.dumps(payload)
            self.health_pub.publish(msg)

    rclpy.init()
    node = SystemMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    run_node()
