"""Pure safety arbitration logic: directional scan hysteresis, sensor timeout, clamps, and E-stop."""
from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple


@dataclass
class DynamicObstacleState:
    obs_id: int
    x: float
    y: float
    vx: float
    vy: float
    radius: float
    is_moving: bool = True


@dataclass
class SafetyConfig:
    cmd_timeout_sec: float = 0.50
    require_sensor_freshness: bool = True
    sensor_timeout_sec: float = 0.36
    scan_noise_floor_m: float = 0.14

    front_cone_half_rad: float = math.radians(24.0)
    rear_cone_half_rad: float = math.radians(26.0)
    side_cone_half_rad: float = math.radians(25.0)

    stop_distance_m: float = 0.42
    stop_release_distance_m: float = 0.48
    slowdown_distance_m: float = 0.65
    slowdown_release_distance_m: float = 0.72
    omni_stop_distance_m: float = 0.22
    min_slowdown_scale: float = 0.45
    deadband_eps: float = 0.005

    vx_min: float = -0.25
    vx_max: float = 0.42
    vy_max: float = 0.20
    wz_max: float = 0.75
    max_accel_vx: float = 1.50
    max_accel_vy: float = 1.20
    max_accel_wz: float = 2.50

    dynamic_evasion_enabled: bool = True
    dynamic_obs_timeout_sec: float = 0.50
    evade_horizon_sec: float = 1.80
    evade_trigger_range_m: float = 2.15
    evade_margin_m: float = 0.68
    evade_min_obs_speed_mps: float = 0.14
    evade_vx_speed_mps: float = 0.25
    evade_vy_speed_mps: float = 0.20


@dataclass
class ScanMetrics:
    front_min_m: float = math.inf
    rear_min_m: float = math.inf
    left_min_m: float = math.inf
    right_min_m: float = math.inf
    omni_min_m: float = math.inf


@dataclass
class SafetyDecision:
    vx: float
    vy: float
    wz: float
    state: str
    speed_scale: float
    relevant_min_range_m: float
    reason: str


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def compute_scan_metrics(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    cfg: SafetyConfig,
) -> ScanMetrics:
    """Compute directional and omnidirectional minimum valid ranges from a LaserScan."""
    metrics = ScanMetrics()
    floor_m = max(cfg.scan_noise_floor_m, range_min)
    ceil_m = range_max if range_max > floor_m else math.inf

    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r <= floor_m or r >= ceil_m:
            continue
        ang = _wrap_angle(angle_min + i * angle_increment)
        if r < metrics.omni_min_m:
            metrics.omni_min_m = r
        if abs(ang) <= cfg.front_cone_half_rad and r < metrics.front_min_m:
            metrics.front_min_m = r
        if abs(ang) >= (math.pi - cfg.rear_cone_half_rad) and r < metrics.rear_min_m:
            metrics.rear_min_m = r
        if abs(ang - 0.5 * math.pi) <= cfg.side_cone_half_rad and r < metrics.left_min_m:
            metrics.left_min_m = r
        if abs(ang + 0.5 * math.pi) <= cfg.side_cone_half_rad and r < metrics.right_min_m:
            metrics.right_min_m = r

    return metrics


def _sanitize_clamp(val: float, low: float, high: float) -> float:
    if not math.isfinite(val):
        return 0.0
    return max(low, min(high, float(val)))


def _slew_limit(current: float, target: float, max_accel: float, dt: float) -> float:
    if dt <= 0.0 or not math.isfinite(dt):
        return target
    max_delta = max(0.0, max_accel) * dt
    delta = target - current
    if abs(delta) <= max_delta:
        return target
    return current + math.copysign(max_delta, delta)


def select_cmd_source(
    has_primary: bool,
    primary_age: float,
    has_fallback: bool,
    fallback_age: float,
    enable_fallback: bool,
    latch_primary_once_seen: bool,
    fallback_switch_timeout: float,
    cmd_timeout: float,
) -> bool:
    """Return True if fallback (/cmd_vel_nav) should be used instead of primary (/cmd_vel_monitored)."""
    if not enable_fallback or not has_fallback:
        return False
    if latch_primary_once_seen and has_primary:
        return False
    primary_stale = (not has_primary) or (primary_age > fallback_switch_timeout)
    return primary_stale and (fallback_age <= cmd_timeout)


def _update_axis_stop_latch(latched: bool, dist_m: float, stop_m: float, release_m: float) -> bool:
    if latched:
        return dist_m < release_m
    return dist_m < stop_m


def _min_cpa_margin_for_candidate(
    cand_vx: float,
    cand_vy: float,
    local_obs: Sequence[Tuple[float, float, float, float, float]],
    horizon_sec: float,
) -> Tuple[float, float]:
    """Return (min signed clearance margin across ALL obstacles, min ttc) for candidate (vx, vy)."""
    min_margin = math.inf
    min_ttc = horizon_sec
    for bx, by, bvx, bvy, req_clr in local_obs:
        rel_vx = bvx - cand_vx
        rel_vy = bvy - cand_vy
        v2 = rel_vx * rel_vx + rel_vy * rel_vy
        closing_dot = -(bx * rel_vx + by * rel_vy)
        t_cpa = max(0.0, min(horizon_sec, closing_dot / v2)) if (v2 > 1e-6 and closing_dot > 0.0) else 0.0
        cx = bx + rel_vx * t_cpa
        cy = by + rel_vy * t_cpa
        margin = math.hypot(cx, cy) - req_clr
        if margin < min_margin:
            min_margin = margin
            min_ttc = t_cpa
    return min_margin, min_ttc


def compute_dynamic_evasion_cmd(
    robot_pose: Tuple[float, float, float],
    obs_frame: str,
    obstacles: Sequence[DynamicObstacleState],
    metrics: ScanMetrics,
    cfg: SafetyConfig,
    cmd_vel: Tuple[float, float] = (0.0, 0.0),
) -> Optional[Tuple[float, float, float]]:
    """Return body-frame (ev_vx, ev_vy, min_ttc) only if cmd_vel threatens collision with moving obstacles.

    Evaluates CPA jointly across ALL nearby moving obstacles and static /scan bounds so
    evasion never steers into another moving obstacle or wall, and stays hands-off when
    Nav2's cmd_vel already maintains safe clearance.
    """
    if not cfg.dynamic_evasion_enabled or not obstacles:
        return None

    rx, ry, ryaw = robot_pose
    c_yaw = math.cos(ryaw)
    s_yaw = math.sin(ryaw)
    cmd_vx, cmd_vy = cmd_vel

    local_obs: List[Tuple[float, float, float, float, float]] = []
    for obs in obstacles:
        if not obs.is_moving:
            continue
        spd = math.hypot(obs.vx, obs.vy)
        if spd < cfg.evade_min_obs_speed_mps:
            continue

        if obs_frame == 'base_footprint':
            bx, by = obs.x, obs.y
            bvx, bvy = obs.vx, obs.vy
        else:
            dx_w = obs.x - rx
            dy_w = obs.y - ry
            bx = dx_w * c_yaw + dy_w * s_yaw
            by = -dx_w * s_yaw + dy_w * c_yaw
            bvx = obs.vx * c_yaw + obs.vy * s_yaw
            bvy = -obs.vx * s_yaw + obs.vy * c_yaw

        if math.hypot(bx, by) > cfg.evade_trigger_range_m:
            continue

        req_clr = max(0.32, obs.radius) + cfg.evade_margin_m
        local_obs.append((bx, by, bvx, bvy, req_clr))

    if not local_obs:
        return None

    # Only intervene if Nav2's current command threatens clearance (0.08m hysteresis prevents chattering).
    cmd_margin, _ = _min_cpa_margin_for_candidate(cmd_vx, cmd_vy, local_obs, cfg.evade_horizon_sec)
    if cmd_margin >= 0.08:
        return None

    vx_b = min(abs(cfg.vx_min), cfg.evade_vx_speed_mps)
    vx_f = min(cfg.vx_max, cfg.evade_vx_speed_mps)
    vy_s = min(cfg.vy_max, cfg.evade_vy_speed_mps)
    side_clear = max(0.38, cfg.omni_stop_distance_m + 0.18)

    candidates = [
        (0.0, 0.0),
        (0.0, vy_s),
        (0.0, -vy_s),
        (-vx_b, 0.0),
        (vx_f, 0.0),
        (0.6 * vx_f, vy_s),
        (0.6 * vx_f, -vy_s),
        (-0.5 * vx_b, vy_s),
        (-0.5 * vx_b, -vy_s),
        (vx_f, 0.75 * vy_s),
        (vx_f, -0.75 * vy_s),
    ]

    best_score = -math.inf
    best_cand: Optional[Tuple[float, float, float]] = None

    for cvx, cvy in candidates:
        if cvx > 0.02 and metrics.front_min_m < cfg.stop_release_distance_m:
            continue
        if cvx < -0.02 and metrics.rear_min_m < cfg.stop_release_distance_m:
            continue
        if cvy > 0.02 and metrics.left_min_m < side_clear:
            continue
        if cvy < -0.02 and metrics.right_min_m < side_clear:
            continue

        margin, ttc = _min_cpa_margin_for_candidate(cvx, cvy, local_obs, cfg.evade_horizon_sec)
        # Prefer genuine CPA clearance gains over chasing cmd_vel direction.
        dev = math.hypot(cvx - cmd_vx, cvy - cmd_vy)
        score = min(margin, 1.25) - 0.05 * dev
        if score > best_score:
            best_score = score
            best_cand = (cvx, cvy, ttc)

    if best_cand is None:
        return None
    cand_margin, _ = _min_cpa_margin_for_candidate(
        best_cand[0], best_cand[1], local_obs, cfg.evade_horizon_sec
    )
    if cand_margin <= cmd_margin + 0.02:
        return None
    return best_cand


class SafetyArbiterLogic:
    """Stateful safety arbiter enforcing E-stop, sensor freshness, directional hysteresis, and accel limits."""

    def __init__(self, cfg: SafetyConfig):
        self._cfg = cfg
        self._zone_state = 'NORMAL'  # NORMAL | SLOWDOWN | OBSTACLE_STOP
        self._front_stopped = False
        self._rear_stopped = False
        self._left_stopped = False
        self._right_stopped = False
        self._slowdown_active = False
        self._prev_out = (0.0, 0.0, 0.0)

    @property
    def zone_state(self) -> str:
        return self._zone_state

    def reset_velocity(self):
        self._prev_out = (0.0, 0.0, 0.0)

    def _select_relevant_range(
        self, vx: float, vy: float, metrics: ScanMetrics
    ) -> float:
        candidates = []
        if vx > self._cfg.deadband_eps:
            candidates.append(metrics.front_min_m)
        elif vx < -self._cfg.deadband_eps:
            candidates.append(metrics.rear_min_m)
        if vy > self._cfg.deadband_eps:
            candidates.append(metrics.left_min_m)
        elif vy < -self._cfg.deadband_eps:
            candidates.append(metrics.right_min_m)
        if not candidates:
            return math.inf
        return min(candidates)

    def evaluate(
        self,
        raw_vx: float,
        raw_vy: float,
        raw_wz: float,
        dt: float,
        estop_active: bool,
        cmd_age_sec: float,
        has_cmd: bool,
        scan_age_sec: float,
        has_scan: bool,
        metrics: ScanMetrics,
        evasion_cmd: Optional[Tuple[float, float, float]] = None,
    ) -> SafetyDecision:
        if estop_active:
            self.reset_velocity()
            self._zone_state = 'ESTOP'
            return SafetyDecision(0.0, 0.0, 0.0, 'ESTOP', 0.0, metrics.omni_min_m, 'ESTOP_ACTIVE')

        sensor_fresh = has_scan and (scan_age_sec <= self._cfg.sensor_timeout_sec)
        if self._cfg.require_sensor_freshness and not sensor_fresh:
            self.reset_velocity()
            self._zone_state = 'SENSOR_TIMEOUT'
            return SafetyDecision(
                0.0, 0.0, 0.0, 'SENSOR_TIMEOUT', 0.0, metrics.omni_min_m,
                f'SCAN_STALE({scan_age_sec:.2f}s)'
            )

        cmd_timed_out = (not has_cmd) or (cmd_age_sec > self._cfg.cmd_timeout_sec)
        evasion_active = evasion_cmd is not None and not cmd_timed_out
        if cmd_timed_out:
            vx_tgt, vy_tgt, wz_tgt = 0.0, 0.0, 0.0
        elif evasion_active:
            vx_tgt = _sanitize_clamp(evasion_cmd[0], self._cfg.vx_min, self._cfg.vx_max)
            vy_tgt = _sanitize_clamp(evasion_cmd[1], -self._cfg.vy_max, self._cfg.vy_max)
            wz_tgt = _sanitize_clamp(raw_wz * 0.4, -self._cfg.wz_max, self._cfg.wz_max)
        else:
            vx_tgt = _sanitize_clamp(raw_vx, self._cfg.vx_min, self._cfg.vx_max)
            vy_tgt = _sanitize_clamp(raw_vy, -self._cfg.vy_max, self._cfg.vy_max)
            wz_tgt = _sanitize_clamp(raw_wz, -self._cfg.wz_max, self._cfg.wz_max)

        # Update per-direction stop latches with hysteresis.
        self._front_stopped = _update_axis_stop_latch(
            self._front_stopped, metrics.front_min_m,
            self._cfg.stop_distance_m, self._cfg.stop_release_distance_m,
        )
        self._rear_stopped = _update_axis_stop_latch(
            self._rear_stopped, metrics.rear_min_m,
            self._cfg.stop_distance_m, self._cfg.stop_release_distance_m,
        )
        side_stop_m = min(self._cfg.stop_distance_m, self._cfg.omni_stop_distance_m + 0.08)
        side_rel_m = side_stop_m + (self._cfg.stop_release_distance_m - self._cfg.stop_distance_m)
        self._left_stopped = _update_axis_stop_latch(
            self._left_stopped, metrics.left_min_m, side_stop_m, side_rel_m,
        )
        self._right_stopped = _update_axis_stop_latch(
            self._right_stopped, metrics.right_min_m, side_stop_m, side_rel_m,
        )

        escaping_backward = (
            vx_tgt < -self._cfg.deadband_eps
            and abs(vy_tgt) <= self._cfg.deadband_eps
            and not self._rear_stopped
        )

        # If omni_min < omni_stop_distance_m, still permit clear directional evasion
        # (clear backup, clear lateral dodge, or in-place yaw away) rather than freezing
        # in the path of a dynamic obstacle; block any direction without clear space.
        omni_close = metrics.omni_min_m < self._cfg.omni_stop_distance_m
        if omni_close and not escaping_backward:
            # Force latches on any direction whose clearance isn't safely open
            if metrics.front_min_m < self._cfg.stop_release_distance_m:
                self._front_stopped = True
            if metrics.rear_min_m < self._cfg.stop_release_distance_m:
                self._rear_stopped = True
            if metrics.left_min_m < side_rel_m:
                self._left_stopped = True
            if metrics.right_min_m < side_rel_m:
                self._right_stopped = True

        rel_range = self._select_relevant_range(vx_tgt, vy_tgt, metrics)

        # Block only the obstructed translational directions, preserving dodge/turn/backup.
        vx_blocked = False
        vy_blocked = False
        if vx_tgt > self._cfg.deadband_eps and self._front_stopped:
            vx_tgt = 0.0
            vx_blocked = True
        elif vx_tgt < -self._cfg.deadband_eps and self._rear_stopped:
            vx_tgt = 0.0
            vx_blocked = True

        if vy_tgt > self._cfg.deadband_eps and self._left_stopped:
            vy_tgt = 0.0
            vy_blocked = True
        elif vy_tgt < -self._cfg.deadband_eps and self._right_stopped:
            vy_tgt = 0.0
            vy_blocked = True
        blocked_motion = vx_blocked or vy_blocked

        if self._slowdown_active:
            if rel_range >= self._cfg.slowdown_release_distance_m:
                self._slowdown_active = False
        else:
            if rel_range < self._cfg.slowdown_distance_m:
                self._slowdown_active = True

        speed_scale = 1.0
        reason = 'OK'
        if cmd_timed_out:
            self._zone_state = 'CMD_TIMEOUT'
            reason = 'CMD_TIMEOUT'
        elif blocked_motion:
            self._zone_state = 'OBSTACLE_STOP'
            speed_scale = 0.0
            reason = f'DIRECTION_BLOCKED({rel_range:.2f}m)'
        elif omni_close and abs(vx_tgt) <= self._cfg.deadband_eps and abs(vy_tgt) <= self._cfg.deadband_eps and abs(wz_tgt) <= self._cfg.deadband_eps:
            self.reset_velocity()
            self._zone_state = 'OBSTACLE_STOP'
            speed_scale = 0.0
            reason = f'OMNI_TOO_CLOSE({metrics.omni_min_m:.2f}m)'
        elif evasion_active:
            self._zone_state = 'SLOWDOWN'
            reason = f'DYNAMIC_EVASION(ttc={evasion_cmd[2]:.2f}s)'
        elif self._slowdown_active and math.isfinite(rel_range):
            self._zone_state = 'SLOWDOWN'
            denom = max(1e-4, self._cfg.slowdown_distance_m - self._cfg.stop_distance_m)
            frac = max(0.0, min(1.0, (rel_range - self._cfg.stop_distance_m) / denom))
            speed_scale = (
                self._cfg.min_slowdown_scale
                + (1.0 - self._cfg.min_slowdown_scale) * frac
            )
            # Only scale translational axes whose directional cone is inside slowdown distance.
            long_range = (
                metrics.front_min_m if vx_tgt > self._cfg.deadband_eps
                else (metrics.rear_min_m if vx_tgt < -self._cfg.deadband_eps else math.inf)
            )
            lat_range = (
                metrics.left_min_m if vy_tgt > self._cfg.deadband_eps
                else (metrics.right_min_m if vy_tgt < -self._cfg.deadband_eps else math.inf)
            )
            if long_range < self._cfg.slowdown_release_distance_m:
                vx_tgt *= speed_scale
            if lat_range < self._cfg.slowdown_release_distance_m:
                vy_tgt *= speed_scale
            reason = f'SLOWDOWN({rel_range:.2f}m,scale={speed_scale:.2f})'
        else:
            self._zone_state = 'NORMAL'

        # Immediate zero clamp on blocked translational axes so blocked direction stops without lag.
        vx_out = 0.0 if vx_blocked else _slew_limit(
            self._prev_out[0], vx_tgt, self._cfg.max_accel_vx, dt
        )
        vy_out = 0.0 if vy_blocked else _slew_limit(
            self._prev_out[1], vy_tgt, self._cfg.max_accel_vy, dt
        )
        wz_out = _slew_limit(self._prev_out[2], wz_tgt, self._cfg.max_accel_wz, dt)

        vx_out = _sanitize_clamp(vx_out, self._cfg.vx_min, self._cfg.vx_max)
        vy_out = _sanitize_clamp(vy_out, -self._cfg.vy_max, self._cfg.vy_max)
        wz_out = _sanitize_clamp(wz_out, -self._cfg.wz_max, self._cfg.wz_max)

        self._prev_out = (vx_out, vy_out, wz_out)
        return SafetyDecision(
            vx_out, vy_out, wz_out, self._zone_state, speed_scale, rel_range, reason
        )
