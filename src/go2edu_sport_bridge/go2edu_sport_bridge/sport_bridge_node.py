#!/usr/bin/env python3
"""Sport bridge node: routes /cmd_vel_safe -> /go2edu/cmd_vel_backend (sim) or /api/sport/request (hardware)."""
import json
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from go2edu_sport_bridge.sport_interface import (
    BridgeLimits,
    HardwareBackendDisabledError,
    HardwareSportBridgeSkeleton,
    UnitreeSportClientSpec,
    assert_high_level_only,
    compute_hardware_action,
    sanitize_and_clamp_twist,
    validate_backend,
)


class SportBridgeNode(Node):
    def __init__(self):
        super().__init__('sport_bridge_node')

        self.declare_parameter('backend', 'simulation')
        self.declare_parameter('allow_hardware_tx', False)
        self.declare_parameter('input_topic', '/cmd_vel_safe')
        self.declare_parameter('sim_backend_topic', '/go2edu/cmd_vel_backend')
        self.declare_parameter('sport_request_topic', UnitreeSportClientSpec.SPORT_REQUEST_TOPIC)
        self.declare_parameter('safety_status_topic', '/go2edu/safety/status')
        self.declare_parameter('status_topic', '/go2edu/sport_bridge/status')
        self.declare_parameter('status_rate_hz', 5.0)
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('cmd_timeout_sec', 0.50)
        self.declare_parameter('deadband', 0.01)
        self.declare_parameter('vx_min', -0.25)
        self.declare_parameter('vx_max', 0.42)
        self.declare_parameter('vy_max', 0.20)
        self.declare_parameter('wz_max', 0.75)

        backend_raw = str(self.get_parameter('backend').value)
        allow_hw = bool(self.get_parameter('allow_hardware_tx').value)
        try:
            self.backend = validate_backend(backend_raw, allow_hardware=allow_hw)
        except HardwareBackendDisabledError as exc:
            self.get_logger().fatal(str(exc))
            raise

        self.input_topic = str(self.get_parameter('input_topic').value)
        self.sim_backend_topic = str(self.get_parameter('sim_backend_topic').value)
        self.sport_request_topic = str(self.get_parameter('sport_request_topic').value)
        self.safety_status_topic = str(self.get_parameter('safety_status_topic').value)
        self.status_topic = str(self.get_parameter('status_topic').value)
        self.status_rate_hz = float(self.get_parameter('status_rate_hz').value)
        self.control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        self.cmd_timeout_sec = float(self.get_parameter('cmd_timeout_sec').value)
        self.deadband = float(self.get_parameter('deadband').value)

        self.limits = BridgeLimits(
            vx_min=float(self.get_parameter('vx_min').value),
            vx_max=float(self.get_parameter('vx_max').value),
            vy_max=float(self.get_parameter('vy_max').value),
            wz_max=float(self.get_parameter('wz_max').value),
        )

        self._rx_count = 0
        self._last_cmd = (0.0, 0.0, 0.0)
        self._last_rx_mono = 0.0
        self._estop_active = False
        self._was_moving = False
        self._req_id = 0
        self._tx_move_count = 0
        self._tx_stop_count = 0

        self.backend_pub = None
        self.sport_pub = None
        self._RequestMsg = None

        if self.backend == 'simulation':
            self._hw_skeleton = HardwareSportBridgeSkeleton()
            self._hw_skeleton.assert_topic_allowed(self.sim_backend_topic)
            self.backend_pub = self.create_publisher(Twist, self.sim_backend_topic, 10)
            self.safety_sub = self.create_subscription(
                String, self.safety_status_topic, self._safety_cb, 10
            )
            target_desc = self.sim_backend_topic
        else:
            assert_high_level_only(self.sport_request_topic)
            from unitree_api.msg import Request as UnitreeRequest

            self._RequestMsg = UnitreeRequest
            self.sport_pub = self.create_publisher(UnitreeRequest, self.sport_request_topic, 10)
            self.safety_sub = self.create_subscription(
                String, self.safety_status_topic, self._safety_cb, 10
            )
            self.create_timer(1.0 / max(1.0, self.control_rate_hz), self._hardware_control_step)
            target_desc = self.sport_request_topic

        self.status_pub = self.create_publisher(String, self.status_topic, 10)
        self.cmd_sub = self.create_subscription(Twist, self.input_topic, self._cmd_cb, 10)
        self.create_timer(1.0 / max(1.0, self.status_rate_hz), self._publish_status)

        self.get_logger().info(
            f'sport_bridge_node started (backend={self.backend}, allow_hardware_tx={allow_hw}): '
            f'{self.input_topic} -> {target_desc} '
            f'(vx:[{self.limits.vx_min:.2f},{self.limits.vx_max:.2f}], '
            f'vy:±{self.limits.vy_max:.2f}, wz:±{self.limits.wz_max:.2f})'
        )

    def _safety_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            state = str(data.get('state', '')).upper()
            estop_flag = bool(data.get('estop_active', False))
            sensor_fresh = data.get('sensor_fresh', True)
            should_stop = estop_flag or state in ('ESTOP', 'SENSOR_TIMEOUT') or (sensor_fresh is False)
            self._estop_active = should_stop
            if should_stop:
                self._last_cmd = (0.0, 0.0, 0.0)
                if self.backend == 'simulation' and self.backend_pub is not None:
                    self.backend_pub.publish(Twist())
                elif self.backend == 'hardware':
                    self.send_emergency_stop()
        except (ValueError, TypeError):
            pass

    def _cmd_cb(self, msg: Twist):
        if self._estop_active:
            self._last_cmd = (0.0, 0.0, 0.0)
            if self.backend == 'simulation' and self.backend_pub is not None:
                self.backend_pub.publish(Twist())
            return
        vx, vy, wz = sanitize_and_clamp_twist(
            msg.linear.x, msg.linear.y, msg.angular.z, self.limits
        )
        self._rx_count += 1
        self._last_cmd = (vx, vy, wz)
        self._last_rx_mono = time.monotonic()

        if self.backend == 'simulation' and self.backend_pub is not None:
            out = Twist()
            out.linear.x = vx
            out.linear.y = vy
            out.angular.z = wz
            self.backend_pub.publish(out)

    def _emit_sport_request(self, api_id: int, parameter: str):
        if self.sport_pub is None or self._RequestMsg is None:
            return
        self._req_id += 1
        req = self._RequestMsg()
        req.header.identity.id = self._req_id
        req.header.identity.api_id = int(api_id)
        req.parameter = parameter
        self.sport_pub.publish(req)

    def _hardware_control_step(self):
        age = (time.monotonic() - self._last_rx_mono) if self._rx_count > 0 else 999.0
        action, (vx, vy, wz) = compute_hardware_action(
            self._last_cmd[0],
            self._last_cmd[1],
            self._last_cmd[2],
            age,
            self.cmd_timeout_sec,
            self._estop_active,
            self._was_moving,
            self.limits,
            self.deadband,
        )
        if action == 'MOVE':
            payload = UnitreeSportClientSpec.build_move_payload(vx, vy, wz)
            self._emit_sport_request(payload['api_id'], payload['parameter'])
            self._was_moving = True
            self._tx_move_count += 1
        elif action == 'STOP':
            payload = UnitreeSportClientSpec.build_stop_payload()
            self._emit_sport_request(payload['api_id'], payload['parameter'])
            self._was_moving = False
            self._tx_stop_count += 1

    def send_emergency_stop(self):
        if self.backend == 'hardware' and self.sport_pub is not None:
            payload = UnitreeSportClientSpec.build_stop_payload()
            self._emit_sport_request(payload['api_id'], payload['parameter'])
            self._was_moving = False
            self._tx_stop_count += 1

    def _publish_status(self):
        age = (time.monotonic() - self._last_rx_mono) if self._rx_count > 0 else 999.0
        payload = {
            'backend': self.backend,
            'hardware_tx_blocked': self.backend != 'hardware',
            'estop_active': self._estop_active,
            'rx_count': self._rx_count,
            'tx_move_count': self._tx_move_count,
            'tx_stop_count': self._tx_stop_count,
            'last_cmd_age_sec': round(age, 4),
            'last_cmd': {
                'vx': round(self._last_cmd[0], 4),
                'vy': round(self._last_cmd[1], 4),
                'wz': round(self._last_cmd[2], 4),
            },
        }
        msg = String()
        msg.data = json.dumps(payload, separators=(',', ':'))
        self.status_pub.publish(msg)


def main():
    rclpy.init()
    node = None
    try:
        node = SportBridgeNode()
        rclpy.spin(node)
    except HardwareBackendDisabledError:
        raise
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.send_emergency_stop()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
