"""Sport bridge backend selector, simulation router, and Unitree SDK2 hardware interface."""
from dataclasses import dataclass
import json
import math
from typing import Dict, Tuple


class HardwareBackendDisabledError(RuntimeError):
    """Raised whenever hardware backend or physical SDK2 publishing is requested without unlock."""


class UnitreeSportClientSpec:
    """Reference mapping schema for Unitree SDK2 SportClient high-level commands."""

    API_ID_DAMP = 1001
    API_ID_BALANCESTAND = 1002
    API_ID_STOPMOVE = 1003
    API_ID_MOVE = 1008

    SPORT_REQUEST_TOPIC = '/api/sport/request'
    LOWCMD_TOPIC = '/lowcmd'
    FORBIDDEN_TOPICS = (SPORT_REQUEST_TOPIC, LOWCMD_TOPIC)

    @classmethod
    def build_move_payload(cls, vx: float, vy: float, wz: float) -> Dict:
        return {
            'api_id': cls.API_ID_MOVE,
            'parameter': json.dumps({'x': float(vx), 'y': float(vy), 'z': float(wz)}, separators=(',', ':')),
        }

    @classmethod
    def build_stop_payload(cls) -> Dict:
        return {
            'api_id': cls.API_ID_STOPMOVE,
            'parameter': '',
        }


@dataclass
class BridgeLimits:
    vx_min: float = -0.25
    vx_max: float = 0.42
    vy_max: float = 0.20
    wz_max: float = 0.75


HARDWARE_DEFAULT_LIMITS = BridgeLimits(
    vx_min=-0.20,
    vx_max=0.30,
    vy_max=0.15,
    wz_max=0.50,
)


def validate_backend(backend: str, allow_hardware: bool = False) -> str:
    """Allow simulation always; allow hardware only when allow_hardware=True."""
    norm = str(backend).strip().lower()
    if norm == 'hardware':
        if not allow_hardware:
            raise HardwareBackendDisabledError(
                'Refusing backend:=hardware: allow_hardware_tx:=true is required to transmit '
                'to physical Go2 EDU (/api/sport/request).'
            )
        return norm
    if norm != 'simulation':
        raise HardwareBackendDisabledError(
            f'Unsupported sport_bridge backend "{backend}". Expected simulation or hardware.'
        )
    return norm


def assert_high_level_only(topic_name: str):
    """Low-level motor commands (/lowcmd) remain strictly blocked in all modes."""
    if str(topic_name).strip() == UnitreeSportClientSpec.LOWCMD_TOPIC:
        raise HardwareBackendDisabledError(
            f'Forbidden low-level hardware topic "{topic_name}" cannot be published.'
        )


def sanitize_and_clamp_twist(
    vx: float, vy: float, wz: float, limits: BridgeLimits
) -> Tuple[float, float, float]:
    """Sanitize non-finite values and clamp to configured bounds."""
    svx = 0.0 if not math.isfinite(vx) else max(limits.vx_min, min(limits.vx_max, float(vx)))
    svy = 0.0 if not math.isfinite(vy) else max(-limits.vy_max, min(limits.vy_max, float(vy)))
    swz = 0.0 if not math.isfinite(wz) else max(-limits.wz_max, min(limits.wz_max, float(wz)))
    return svx, svy, swz


def compute_hardware_action(
    vx: float,
    vy: float,
    wz: float,
    cmd_age_sec: float,
    cmd_timeout_sec: float,
    estop_active: bool,
    was_moving: bool,
    limits: BridgeLimits,
    deadband: float = 0.01,
) -> Tuple[str, Tuple[float, float, float]]:
    """Decide whether hardware loop should emit MOVE, STOP, or remain IDLE."""
    if estop_active or cmd_age_sec > cmd_timeout_sec:
        return ('STOP' if was_moving or estop_active else 'IDLE'), (0.0, 0.0, 0.0)

    cvx, cvy, cwz = sanitize_and_clamp_twist(vx, vy, wz, limits)
    if abs(cvx) < deadband:
        cvx = 0.0
    if abs(cvy) < deadband:
        cvy = 0.0
    if abs(cwz) < deadband:
        cwz = 0.0

    if cvx == 0.0 and cvy == 0.0 and cwz == 0.0:
        return ('STOP' if was_moving else 'IDLE'), (0.0, 0.0, 0.0)
    return 'MOVE', (cvx, cvy, cwz)


class HardwareSportBridgeSkeleton:
    """Legacy safety helper that refuses unguarded hardware publishing."""

    def __init__(self):
        self.forbidden_topics = UnitreeSportClientSpec.FORBIDDEN_TOPICS

    def assert_topic_allowed(self, topic_name: str):
        if topic_name in self.forbidden_topics:
            raise HardwareBackendDisabledError(
                f'Forbidden physical hardware topic "{topic_name}" cannot be published.'
            )

    def send_move(self, vx: float, vy: float, wz: float):
        _ = UnitreeSportClientSpec.build_move_payload(vx, vy, wz)
        raise HardwareBackendDisabledError(
            f'Refusing to publish Move(api_id={UnitreeSportClientSpec.API_ID_MOVE}) '
            f'to {UnitreeSportClientSpec.SPORT_REQUEST_TOPIC}: hardware backend disabled.'
        )

    def send_stop(self):
        _ = UnitreeSportClientSpec.build_stop_payload()
        raise HardwareBackendDisabledError(
            f'Refusing to publish StopMove(api_id={UnitreeSportClientSpec.API_ID_STOPMOVE}) '
            f'to {UnitreeSportClientSpec.SPORT_REQUEST_TOPIC}: hardware backend disabled.'
        )

    def publish_sport_request(self, _payload: Dict):
        raise HardwareBackendDisabledError(
            f'Refusing publish to {UnitreeSportClientSpec.SPORT_REQUEST_TOPIC}: hardware disabled.'
        )

    def publish_lowcmd(self, _raw_cmd: object):
        raise HardwareBackendDisabledError(
            f'Refusing publish to {UnitreeSportClientSpec.LOWCMD_TOPIC}: low-level hardware disabled.'
        )
