#!/usr/bin/env python3
"""Bridge tracked dynamic obstacle velocities to a self-clearing PointCloud2 for Nav2 local_costmap."""

from __future__ import annotations

import json
import math
import struct
from typing import Dict, List, Optional, Tuple


def _quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def generate_predicted_points(
    obstacles: List[Dict[str, object]],
    robot_pose_xyyaw: Optional[Tuple[float, float, float]] = None,
    horizons_sec: Tuple[float, ...] = (0.20, 0.45, 0.75, 1.10, 1.45),
    max_proj_dist_m: float = 1.25,
    robot_exclusion_radius_m: float = 0.0,
    robot_half_length_m: float = 0.37,
    robot_half_width_m: float = 0.21,
    min_speed_mps: float = 0.18,
    ring_samples: int = 8,
    clearing_ring_rays: int = 180,
    clearing_ring_radius_m: float = 4.2,
    obs_age_sec: float = 0.0,
) -> List[Tuple[float, float, float]]:
    """Generate base_footprint-frame clearing ring + predicted moving obstacle points.

    Points at clearing_ring_radius_m (4.2m) exceed obstacle_max_range (3.2m) and fall
    inside raytrace_max_range (4.5m), so predicted_obstacle_layer wipes all stale
    predictions across 360 deg on every tick before marking fresh projections.
    """
    pts: List[Tuple[float, float, float]] = []

    if clearing_ring_rays > 0:
        for i in range(clearing_ring_rays):
            theta = 2.0 * math.pi * i / float(clearing_ring_rays)
            pts.append((
                clearing_ring_radius_m * math.cos(theta),
                clearing_ring_radius_m * math.sin(theta),
                0.35,
            ))

    if robot_pose_xyyaw is None:
        return pts

    rx, ry, ryaw = robot_pose_xyyaw
    cyaw = math.cos(-ryaw)
    syaw = math.sin(-ryaw)

    for obs in obstacles:
        if not obs.get('is_moving', False):
            continue
        speed = float(obs.get('speed', 0.0))
        if speed < min_speed_mps:
            continue
        ox = float(obs['x'])
        oy = float(obs['y'])
        vx = float(obs['vx'])
        vy = float(obs['vy'])
        radius = max(0.15, float(obs.get('radius', 0.25)) + 0.03)

        for dt in horizons_sec:
            eff_dt = dt + max(0.0, obs_age_sec)
            dx = vx * eff_dt
            dy = vy * eff_dt
            dist = math.hypot(dx, dy)
            if dist > max_proj_dist_m and dist > 1e-6:
                scale = max_proj_dist_m / dist
                dx *= scale
                dy *= scale
            cx_odom = ox + dx
            cy_odom = oy + dy
            for k in range(ring_samples):
                theta = 2.0 * math.pi * k / float(ring_samples)
                px_odom = cx_odom + radius * math.cos(theta)
                py_odom = cy_odom + radius * math.sin(theta)
                rel_x = px_odom - rx
                rel_y = py_odom - ry
                bx = rel_x * cyaw - rel_y * syaw
                by = rel_x * syaw + rel_y * cyaw
                if abs(bx) < robot_half_length_m and abs(by) < robot_half_width_m:
                    continue
                if robot_exclusion_radius_m > 0.0 and math.hypot(bx, by) < robot_exclusion_radius_m:
                    continue
                pts.append((bx, by, 0.35))
    return pts


def main() -> None:
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import String

    def build_pointcloud2(frame_id: str, stamp, points: List[Tuple[float, float, float]]) -> PointCloud2:
        msg = PointCloud2()
        msg.header.frame_id = frame_id
        msg.header.stamp = stamp
        msg.height = 1
        msg.width = len(points)
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(points)
        msg.is_dense = True
        if points:
            buf = bytearray(12 * len(points))
            for idx, (x, y, z) in enumerate(points):
                struct.pack_into('<fff', buf, idx * 12, float(x), float(y), float(z))
            msg.data = bytes(buf)
        else:
            msg.data = b''
        return msg

    class DynamicObstacleCostmapBridge(Node):
        def __init__(self) -> None:
            super().__init__('dynamic_obstacle_costmap_bridge')
            self.declare_parameter('info_topic', '/go2edu/obstacles/dynamic_info')
            self.declare_parameter('odom_topic', '/odom')
            self.declare_parameter('output_topic', '/go2edu/obstacles/predicted_cloud')
            self.declare_parameter('base_frame', 'base_footprint')
            self.declare_parameter('publish_rate_hz', 15.0)
            self.declare_parameter('stale_timeout_sec', 0.45)
            self.declare_parameter('max_proj_dist_m', 1.25)
            self.declare_parameter('robot_exclusion_radius_m', 0.0)
            self.declare_parameter('robot_half_length_m', 0.37)
            self.declare_parameter('robot_half_width_m', 0.21)

            info_topic = str(self.get_parameter('info_topic').value)
            odom_topic = str(self.get_parameter('odom_topic').value)
            output_topic = str(self.get_parameter('output_topic').value)
            self._base_frame = str(self.get_parameter('base_frame').value)
            rate_hz = max(1.0, float(self.get_parameter('publish_rate_hz').value))
            self._stale_timeout_sec = float(self.get_parameter('stale_timeout_sec').value)
            self._max_proj_dist_m = float(self.get_parameter('max_proj_dist_m').value)
            self._robot_exclusion_radius_m = float(self.get_parameter('robot_exclusion_radius_m').value)
            self._robot_half_length_m = float(self.get_parameter('robot_half_length_m').value)
            self._robot_half_width_m = float(self.get_parameter('robot_half_width_m').value)

            qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            self._pub = self.create_publisher(PointCloud2, output_topic, qos)
            self.create_subscription(String, info_topic, self._info_cb, qos)
            self.create_subscription(Odometry, odom_topic, self._odom_cb, qos)

            self._robot_pose: Optional[Tuple[float, float, float]] = None
            self._latest_obstacles: List[Dict[str, object]] = []
            self._last_info_ns: int = 0
            self._last_obs_stamp_sec: float = 0.0
            self._timer = self.create_timer(1.0 / rate_hz, self._on_timer)

        def _odom_cb(self, msg: Odometry) -> None:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            self._robot_pose = (float(p.x), float(p.y), _quat_to_yaw(q.x, q.y, q.z, q.w))

        def _info_cb(self, msg: String) -> None:
            try:
                payload = json.loads(msg.data)
            except json.JSONDecodeError:
                return
            self._latest_obstacles = list(payload.get('obstacles', []))
            self._last_info_ns = self.get_clock().now().nanoseconds
            try:
                self._last_obs_stamp_sec = float(payload.get('stamp_sec', 0.0) or 0.0)
            except (TypeError, ValueError):
                self._last_obs_stamp_sec = 0.0

        def _on_timer(self) -> None:
            now = self.get_clock().now()
            now_ns = now.nanoseconds
            age_sec = (now_ns - self._last_info_ns) * 1e-9 if self._last_info_ns > 0 else math.inf
            obstacles = self._latest_obstacles if age_sec <= self._stale_timeout_sec else []
            obs_age = 0.0
            if self._last_obs_stamp_sec > 0.0 and now_ns > 0:
                obs_age = max(0.0, min(0.35, (now_ns * 1e-9) - self._last_obs_stamp_sec))
            pts = generate_predicted_points(
                obstacles=obstacles,
                robot_pose_xyyaw=self._robot_pose,
                max_proj_dist_m=self._max_proj_dist_m,
                robot_exclusion_radius_m=self._robot_exclusion_radius_m,
                robot_half_length_m=self._robot_half_length_m,
                robot_half_width_m=self._robot_half_width_m,
                obs_age_sec=obs_age,
            )
            cloud = build_pointcloud2(self._base_frame, now.to_msg(), pts)
            self._pub.publish(cloud)

    rclpy.init()
    node = DynamicObstacleCostmapBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
