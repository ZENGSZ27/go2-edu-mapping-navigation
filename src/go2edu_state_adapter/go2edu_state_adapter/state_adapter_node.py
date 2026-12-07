#!/usr/bin/env python3
"""State adapter node: /ground_truth/odom -> /odom + TF(odom->base_footprint->base)."""
import json
import math
import time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster

from go2edu_state_adapter.odom_math import (
    NoiseConfig,
    OdomNoiseModel,
    compute_localization_error,
    decompose_planar_and_body,
)


class StateAdapterNode(Node):
    def __init__(self):
        super().__init__('state_adapter_node')

        self.declare_parameter('ground_truth_topic', '/ground_truth/odom')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('error_topic', '/go2edu/localization/error')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('footprint_frame', 'base_footprint')
        self.declare_parameter('base_frame', 'base')

        self.declare_parameter('zero_origin_at_start', True)
        self.declare_parameter('odom_noise_enabled', False)
        self.declare_parameter('noise_pos_std_m', 0.015)
        self.declare_parameter('noise_yaw_std_rad', 0.010)
        self.declare_parameter('noise_vel_std', 0.015)
        self.declare_parameter('drift_vx_bias_mps', 0.005)
        self.declare_parameter('drift_wz_bias_rps', 0.003)
        self.declare_parameter('noise_seed', 42)
        self.declare_parameter('error_publish_rate_hz', 10.0)

        self.gt_topic = str(self.get_parameter('ground_truth_topic').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.error_topic = str(self.get_parameter('error_topic').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.footprint_frame = str(self.get_parameter('footprint_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.zero_origin = bool(self.get_parameter('zero_origin_at_start').value)
        self.error_rate_hz = float(self.get_parameter('error_publish_rate_hz').value)

        noise_cfg = NoiseConfig(
            enabled=bool(self.get_parameter('odom_noise_enabled').value),
            pos_std_m=float(self.get_parameter('noise_pos_std_m').value),
            yaw_std_rad=float(self.get_parameter('noise_yaw_std_rad').value),
            vel_std=float(self.get_parameter('noise_vel_std').value),
            drift_vx_bias_mps=float(self.get_parameter('drift_vx_bias_mps').value),
            drift_wz_bias_rps=float(self.get_parameter('drift_wz_bias_rps').value),
            seed=int(self.get_parameter('noise_seed').value),
        )
        self._noise_enabled = noise_cfg.enabled
        self._noise_model = OdomNoiseModel(noise_cfg)

        self._init_xy = None
        self._last_msg_mono = None
        self._last_err_pub_mono = 0.0
        self._logged_first = False

        self.tf_broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 20)
        self.error_pub = self.create_publisher(String, self.error_topic, 10)
        self.gt_sub = self.create_subscription(
            Odometry, self.gt_topic, self._gt_callback, 20
        )

        self.get_logger().info(
            f'state_adapter_node started: {self.gt_topic} -> {self.odom_topic} '
            f'+ TF({self.odom_frame}->{self.footprint_frame}->{self.base_frame}), '
            f'odom_noise_enabled={self._noise_enabled}'
        )

    def _gt_callback(self, msg: Odometry):
        now_mono = time.monotonic()
        dt = 0.02 if self._last_msg_mono is None else (now_mono - self._last_msg_mono)
        self._last_msg_mono = now_mono

        px = msg.pose.pose.position.x
        py = msg.pose.pose.position.y
        pz = msg.pose.pose.position.z
        q = msg.pose.pose.orientation

        if self.zero_origin and self._init_xy is None:
            self._init_xy = (px, py)

        gt_ox, gt_oy, gt_yaw, _, base_z, rp_quat = decompose_planar_and_body(
            px, py, pz, q.x, q.y, q.z, q.w, origin_xy=self._init_xy
        )

        est_x, est_y, est_yaw, est_vx, est_vy, est_wz = self._noise_model.apply(
            gt_ox,
            gt_oy,
            gt_yaw,
            msg.twist.twist.linear.x,
            msg.twist.twist.linear.y,
            msg.twist.twist.angular.z,
            dt,
        )

        est_qz = math.sin(0.5 * est_yaw)
        est_qw = math.cos(0.5 * est_yaw)

        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            stamp = self.get_clock().now().to_msg()

        tf_odom_fp = TransformStamped()
        tf_odom_fp.header.stamp = stamp
        tf_odom_fp.header.frame_id = self.odom_frame
        tf_odom_fp.child_frame_id = self.footprint_frame
        tf_odom_fp.transform.translation.x = est_x
        tf_odom_fp.transform.translation.y = est_y
        tf_odom_fp.transform.translation.z = 0.0
        tf_odom_fp.transform.rotation.x = 0.0
        tf_odom_fp.transform.rotation.y = 0.0
        tf_odom_fp.transform.rotation.z = est_qz
        tf_odom_fp.transform.rotation.w = est_qw

        tf_fp_base = TransformStamped()
        tf_fp_base.header.stamp = stamp
        tf_fp_base.header.frame_id = self.footprint_frame
        tf_fp_base.child_frame_id = self.base_frame
        tf_fp_base.transform.translation.x = 0.0
        tf_fp_base.transform.translation.y = 0.0
        tf_fp_base.transform.translation.z = base_z
        tf_fp_base.transform.rotation.x = rp_quat[0]
        tf_fp_base.transform.rotation.y = rp_quat[1]
        tf_fp_base.transform.rotation.z = rp_quat[2]
        tf_fp_base.transform.rotation.w = rp_quat[3]

        self.tf_broadcaster.sendTransform([tf_odom_fp, tf_fp_base])

        out = Odometry()
        out.header.stamp = stamp
        out.header.frame_id = self.odom_frame
        out.child_frame_id = self.footprint_frame
        out.pose.pose.position.x = est_x
        out.pose.pose.position.y = est_y
        out.pose.pose.position.z = 0.0
        out.pose.pose.orientation.x = 0.0
        out.pose.pose.orientation.y = 0.0
        out.pose.pose.orientation.z = est_qz
        out.pose.pose.orientation.w = est_qw
        out.twist = msg.twist
        out.twist.twist.linear.x = est_vx
        out.twist.twist.linear.y = est_vy
        out.twist.twist.angular.z = est_wz
        self.odom_pub.publish(out)

        if (now_mono - self._last_err_pub_mono) >= (1.0 / max(1.0, self.error_rate_hz)):
            self._last_err_pub_mono = now_mono
            dx, dy, pos_err, yaw_err = compute_localization_error(
                est_x, est_y, est_yaw, gt_ox, gt_oy, gt_yaw
            )
            err_payload = {
                'stamp_sec': float(stamp.sec) + float(stamp.nanosec) * 1e-9,
                'odom_noise_enabled': self._noise_enabled,
                'dx_m': round(dx, 6),
                'dy_m': round(dy, 6),
                'position_error_m': round(pos_err, 6),
                'yaw_error_rad': round(yaw_err, 6),
                'gt_pose': {'x': round(gt_ox, 4), 'y': round(gt_oy, 4), 'yaw': round(gt_yaw, 4)},
                'odom_pose': {'x': round(est_x, 4), 'y': round(est_y, 4), 'yaw': round(est_yaw, 4)},
            }
            err_msg = String()
            err_msg.data = json.dumps(err_payload, separators=(',', ':'))
            self.error_pub.publish(err_msg)

        if not self._logged_first:
            self._logged_first = True
            self.get_logger().info(
                f'First ground-truth odom received: origin=({px:.3f}, {py:.3f}), '
                f'z={pz:.3f}, yaw={gt_yaw:.3f}'
            )


def main():
    rclpy.init()
    node = StateAdapterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
