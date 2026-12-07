#!/usr/bin/env python3
"""Safety arbiter node: /cmd_vel_monitored (or fallback) -> /cmd_vel_safe."""
import json
import math
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from go2edu_safety.safety_logic import (
    DynamicObstacleState,
    SafetyArbiterLogic,
    SafetyConfig,
    ScanMetrics,
    compute_dynamic_evasion_cmd,
    compute_scan_metrics,
    select_cmd_source,
)


class SafetyArbiterNode(Node):
    def __init__(self):
        super().__init__('safety_arbiter_node')

        self.declare_parameter('input_topic', '/cmd_vel_monitored')
        self.declare_parameter('fallback_input_topic', '/cmd_vel_nav')
        self.declare_parameter('enable_fallback_input', True)
        self.declare_parameter('latch_primary_once_seen', True)
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('output_topic', '/cmd_vel_safe')
        self.declare_parameter('status_topic', '/go2edu/safety/status')
        self.declare_parameter('estop_service', '/go2edu/safety/estop')
        self.declare_parameter('release_estop_service', '/go2edu/safety/release_estop')

        self.declare_parameter('control_rate_hz', 50.0)
        self.declare_parameter('status_rate_hz', 10.0)
        self.declare_parameter('cmd_timeout_sec', 0.50)
        self.declare_parameter('fallback_switch_timeout_sec', 0.60)

        self.declare_parameter('require_sensor_freshness', True)
        self.declare_parameter('sensor_timeout_sec', 0.50)
        self.declare_parameter('scan_noise_floor_m', 0.14)

        self.declare_parameter('front_cone_half_deg', 30.0)
        self.declare_parameter('rear_cone_half_deg', 30.0)
        self.declare_parameter('side_cone_half_deg', 30.0)

        self.declare_parameter('stop_distance_m', 0.46)
        self.declare_parameter('stop_release_distance_m', 0.56)
        self.declare_parameter('slowdown_distance_m', 0.90)
        self.declare_parameter('slowdown_release_distance_m', 1.02)
        self.declare_parameter('omni_stop_distance_m', 0.28)
        self.declare_parameter('min_slowdown_scale', 0.25)
        self.declare_parameter('deadband_eps', 0.005)

        self.declare_parameter('vx_min', -0.25)
        self.declare_parameter('vx_max', 0.42)
        self.declare_parameter('vy_max', 0.20)
        self.declare_parameter('wz_max', 0.75)
        self.declare_parameter('max_accel_vx', 1.50)
        self.declare_parameter('max_accel_vy', 1.20)
        self.declare_parameter('max_accel_wz', 2.50)

        self.declare_parameter('dynamic_evasion_enabled', True)
        self.declare_parameter('dynamic_info_topic', '/go2edu/obstacles/dynamic_info')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('dynamic_obs_timeout_sec', 0.60)
        self.declare_parameter('evade_horizon_sec', 1.00)
        self.declare_parameter('evade_trigger_range_m', 1.25)
        self.declare_parameter('evade_margin_m', 0.42)
        self.declare_parameter('evade_min_obs_speed_mps', 0.18)
        self.declare_parameter('evade_vx_speed_mps', 0.22)
        self.declare_parameter('evade_vy_speed_mps', 0.18)

        self.input_topic = str(self.get_parameter('input_topic').value)
        self.fallback_topic = str(self.get_parameter('fallback_input_topic').value)
        self.enable_fallback = bool(self.get_parameter('enable_fallback_input').value)
        self.latch_primary = bool(self.get_parameter('latch_primary_once_seen').value)
        self.scan_topic = str(self.get_parameter('scan_topic').value)
        self.output_topic = str(self.get_parameter('output_topic').value)
        self.status_topic = str(self.get_parameter('status_topic').value)
        self.dynamic_info_topic = str(self.get_parameter('dynamic_info_topic').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.estop_service = str(self.get_parameter('estop_service').value)
        self.release_estop_service = str(self.get_parameter('release_estop_service').value)

        self.control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        self.status_rate_hz = float(self.get_parameter('status_rate_hz').value)
        self.fallback_switch_timeout = float(
            self.get_parameter('fallback_switch_timeout_sec').value
        )

        self.cfg = SafetyConfig(
            cmd_timeout_sec=float(self.get_parameter('cmd_timeout_sec').value),
            require_sensor_freshness=bool(
                self.get_parameter('require_sensor_freshness').value
            ),
            sensor_timeout_sec=float(self.get_parameter('sensor_timeout_sec').value),
            scan_noise_floor_m=float(self.get_parameter('scan_noise_floor_m').value),
            front_cone_half_rad=math.radians(
                float(self.get_parameter('front_cone_half_deg').value)
            ),
            rear_cone_half_rad=math.radians(
                float(self.get_parameter('rear_cone_half_deg').value)
            ),
            side_cone_half_rad=math.radians(
                float(self.get_parameter('side_cone_half_deg').value)
            ),
            stop_distance_m=float(self.get_parameter('stop_distance_m').value),
            stop_release_distance_m=float(
                self.get_parameter('stop_release_distance_m').value
            ),
            slowdown_distance_m=float(self.get_parameter('slowdown_distance_m').value),
            slowdown_release_distance_m=float(
                self.get_parameter('slowdown_release_distance_m').value
            ),
            omni_stop_distance_m=float(self.get_parameter('omni_stop_distance_m').value),
            min_slowdown_scale=float(self.get_parameter('min_slowdown_scale').value),
            deadband_eps=float(self.get_parameter('deadband_eps').value),
            vx_min=float(self.get_parameter('vx_min').value),
            vx_max=float(self.get_parameter('vx_max').value),
            vy_max=float(self.get_parameter('vy_max').value),
            wz_max=float(self.get_parameter('wz_max').value),
            max_accel_vx=float(self.get_parameter('max_accel_vx').value),
            max_accel_vy=float(self.get_parameter('max_accel_vy').value),
            max_accel_wz=float(self.get_parameter('max_accel_wz').value),
            dynamic_evasion_enabled=bool(self.get_parameter('dynamic_evasion_enabled').value),
            dynamic_obs_timeout_sec=float(self.get_parameter('dynamic_obs_timeout_sec').value),
            evade_horizon_sec=float(self.get_parameter('evade_horizon_sec').value),
            evade_trigger_range_m=float(self.get_parameter('evade_trigger_range_m').value),
            evade_margin_m=float(self.get_parameter('evade_margin_m').value),
            evade_min_obs_speed_mps=float(self.get_parameter('evade_min_obs_speed_mps').value),
            evade_vx_speed_mps=float(self.get_parameter('evade_vx_speed_mps').value),
            evade_vy_speed_mps=float(self.get_parameter('evade_vy_speed_mps').value),
        )
        self._logic = SafetyArbiterLogic(self.cfg)

        self._estop_active = False
        self._estop_release_mono = 0.0
        self._await_fresh_cmd_after_estop = False
        self._last_published_state = None
        self._primary_cmd = (0.0, 0.0, 0.0)
        self._primary_mono = 0.0
        self._has_primary = False

        self._fallback_cmd = (0.0, 0.0, 0.0)
        self._fallback_mono = 0.0
        self._has_fallback = False

        self._scan_metrics = ScanMetrics()
        self._scan_mono = 0.0
        self._has_scan = False

        self._robot_pose = (0.0, 0.0, 0.0)
        self._has_odom = False
        self._dyn_obstacles = []
        self._dyn_frame = 'odom'
        self._dyn_mono = 0.0

        self._last_step_mono = time.monotonic()
        self._last_status_mono = 0.0

        self.cmd_pub = self.create_publisher(Twist, self.output_topic, 10)
        self.status_pub = self.create_publisher(String, self.status_topic, 10)

        self.create_subscription(Twist, self.input_topic, self._primary_cb, 10)
        if self.enable_fallback and self.fallback_topic and self.fallback_topic != self.input_topic:
            self.create_subscription(Twist, self.fallback_topic, self._fallback_cb, 10)
        self.create_subscription(
            LaserScan, self.scan_topic, self._scan_cb, qos_profile_sensor_data
        )
        self.create_subscription(Odometry, self.odom_topic, self._odom_cb, 20)
        self.create_subscription(String, self.dynamic_info_topic, self._dynamic_info_cb, 10)

        self.create_service(Trigger, self.estop_service, self._estop_srv_cb)
        self.create_service(Trigger, self.release_estop_service, self._release_estop_srv_cb)

        self.create_timer(
            1.0 / max(1.0, self.control_rate_hz),
            self._control_loop,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

        self.get_logger().info(
            f'safety_arbiter_node started: {self.input_topic} -> {self.output_topic} '
            f'(sensor_timeout={self.cfg.sensor_timeout_sec:.2f}s, '
            f'stop={self.cfg.stop_distance_m:.2f}m, slow={self.cfg.slowdown_distance_m:.2f}m)'
        )

    def _primary_cb(self, msg: Twist):
        self._primary_cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
        self._primary_mono = time.monotonic()
        self._has_primary = True
        if not self._estop_active and self._await_fresh_cmd_after_estop and self._primary_mono > self._estop_release_mono:
            self._await_fresh_cmd_after_estop = False

    def _fallback_cb(self, msg: Twist):
        self._fallback_cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
        self._fallback_mono = time.monotonic()
        self._has_fallback = True
        if not self._estop_active and self._await_fresh_cmd_after_estop and self._fallback_mono > self._estop_release_mono:
            self._await_fresh_cmd_after_estop = False

    def _scan_cb(self, msg: LaserScan):
        self._scan_metrics = compute_scan_metrics(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
            self.cfg,
        )
        self._scan_mono = time.monotonic()
        self._has_scan = True

    def _odom_cb(self, msg: Odometry):
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self._robot_pose = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            math.atan2(siny, cosy),
        )
        self._has_odom = True

    def _dynamic_info_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self._dyn_frame = str(data.get('frame_id', 'odom'))
            parsed = []
            for obs in data.get('obstacles', []):
                parsed.append(
                    DynamicObstacleState(
                        obs_id=int(obs.get('id', 0)),
                        x=float(obs.get('x', 0.0)),
                        y=float(obs.get('y', 0.0)),
                        vx=float(obs.get('vx', 0.0)),
                        vy=float(obs.get('vy', 0.0)),
                        radius=float(obs.get('radius', 0.25)),
                        is_moving=bool(obs.get('is_moving', False)),
                    )
                )
            self._dyn_obstacles = parsed
            self._dyn_mono = time.monotonic()
        except Exception:
            pass

    def _publish_status_payload(
        self,
        now_mono: float,
        decision,
        active_source: str,
        scan_age: float,
        raw_vx: float,
        raw_vy: float,
        raw_wz: float,
        force: bool = False,
    ) -> None:
        state_changed = decision.state != self._last_published_state
        if not force and not state_changed and (now_mono - self._last_status_mono) < (1.0 / max(1.0, self.status_rate_hz)):
            return
        self._last_status_mono = now_mono
        self._last_published_state = decision.state
        payload = {
            'state': decision.state,
            'estop_active': self._estop_active,
            'active_source': active_source,
            'sensor_fresh': self._has_scan and (scan_age <= self.cfg.sensor_timeout_sec),
            'scan_age_sec': round(scan_age, 4),
            'min_scan_range_m': (
                round(decision.relevant_min_range_m, 4)
                if math.isfinite(decision.relevant_min_range_m)
                else None
            ),
            'omni_min_range_m': (
                round(self._scan_metrics.omni_min_m, 4)
                if math.isfinite(self._scan_metrics.omni_min_m)
                else None
            ),
            'speed_scale': round(decision.speed_scale, 4),
            'cmd_in': {'vx': round(raw_vx, 4), 'vy': round(raw_vy, 4), 'wz': round(raw_wz, 4)},
            'cmd_out': {'vx': round(decision.vx, 4), 'vy': round(decision.vy, 4), 'wz': round(decision.wz, 4)},
            'reason': decision.reason,
        }
        msg = String()
        msg.data = json.dumps(payload, separators=(',', ':'))
        self.status_pub.publish(msg)

    def _estop_srv_cb(self, _request, response):
        now_mono = time.monotonic()
        self._estop_active = True
        self._await_fresh_cmd_after_estop = True
        self._primary_cmd = (0.0, 0.0, 0.0)
        self._fallback_cmd = (0.0, 0.0, 0.0)
        self._logic.reset_velocity()
        self.cmd_pub.publish(Twist())
        scan_age = (now_mono - self._scan_mono) if self._has_scan else 999.0
        dec = self._logic.evaluate(
            0.0, 0.0, 0.0, 0.02, True, 999.0, False, scan_age, self._has_scan, self._scan_metrics
        )
        self._publish_status_payload(now_mono, dec, self.input_topic, scan_age, 0.0, 0.0, 0.0, force=True)
        response.success = True
        response.message = 'E-STOP engaged; /cmd_vel_safe locked to zero'
        self.get_logger().warn(response.message)
        return response

    def _release_estop_srv_cb(self, _request, response):
        now_mono = time.monotonic()
        self._estop_active = False
        self._estop_release_mono = now_mono
        self._await_fresh_cmd_after_estop = True
        self._primary_cmd = (0.0, 0.0, 0.0)
        self._fallback_cmd = (0.0, 0.0, 0.0)
        self._logic.reset_velocity()
        self.cmd_pub.publish(Twist())
        scan_age = (now_mono - self._scan_mono) if self._has_scan else 999.0
        dec = self._logic.evaluate(
            0.0, 0.0, 0.0, 0.02, False, 999.0, False, scan_age, self._has_scan, self._scan_metrics
        )
        self._publish_status_payload(now_mono, dec, self.input_topic, scan_age, 0.0, 0.0, 0.0, force=True)
        response.success = True
        response.message = 'E-STOP released'
        self.get_logger().info(response.message)
        return response

    def _control_loop(self):
        now_mono = time.monotonic()
        dt = now_mono - self._last_step_mono
        self._last_step_mono = now_mono
        if dt <= 0.0 or dt > 0.25:
            dt = 1.0 / max(1.0, self.control_rate_hz)

        primary_age = (now_mono - self._primary_mono) if self._has_primary else 999.0
        fallback_age = (now_mono - self._fallback_mono) if self._has_fallback else 999.0

        use_fallback = select_cmd_source(
            has_primary=self._has_primary,
            primary_age=primary_age,
            has_fallback=self._has_fallback,
            fallback_age=fallback_age,
            enable_fallback=self.enable_fallback,
            latch_primary_once_seen=self.latch_primary,
            fallback_switch_timeout=self.fallback_switch_timeout,
            cmd_timeout=self.cfg.cmd_timeout_sec,
        )

        if use_fallback:
            raw_vx, raw_vy, raw_wz = self._fallback_cmd
            cmd_age = fallback_age
            has_cmd = True
            active_source = self.fallback_topic
        else:
            raw_vx, raw_vy, raw_wz = self._primary_cmd
            cmd_age = primary_age
            has_cmd = self._has_primary
            active_source = self.input_topic

        if self._await_fresh_cmd_after_estop:
            raw_vx, raw_vy, raw_wz = 0.0, 0.0, 0.0
            cmd_age = 999.0
            has_cmd = False

        scan_age = (now_mono - self._scan_mono) if self._has_scan else 999.0

        evasion_cmd = None
        if (
            self.cfg.dynamic_evasion_enabled
            and not self._await_fresh_cmd_after_estop
            and self._dyn_obstacles
            and (now_mono - self._dyn_mono) <= self.cfg.dynamic_obs_timeout_sec
            and (self._dyn_frame == 'base_footprint' or self._has_odom)
        ):
            evasion_cmd = compute_dynamic_evasion_cmd(
                robot_pose=self._robot_pose,
                obs_frame=self._dyn_frame,
                obstacles=self._dyn_obstacles,
                metrics=self._scan_metrics,
                cfg=self.cfg,
                cmd_vel=(raw_vx, raw_vy),
            )

        decision = self._logic.evaluate(
            raw_vx=raw_vx,
            raw_vy=raw_vy,
            raw_wz=raw_wz,
            dt=dt,
            estop_active=self._estop_active,
            cmd_age_sec=cmd_age,
            has_cmd=has_cmd,
            scan_age_sec=scan_age,
            has_scan=self._has_scan,
            metrics=self._scan_metrics,
            evasion_cmd=evasion_cmd,
        )

        out = Twist()
        out.linear.x = decision.vx
        out.linear.y = decision.vy
        out.angular.z = decision.wz
        self.cmd_pub.publish(out)

        self._publish_status_payload(
            now_mono, decision, active_source, scan_age, raw_vx, raw_vy, raw_wz, force=False
        )


def main():
    rclpy.init()
    node = SafetyArbiterNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
