"""Ground-truth collision geometry checks (robot OBB vs static boxes/cylinders, bounds, dynamic obstacles)."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Sequence, Tuple

import yaml


@dataclass(frozen=True)
class RobotFootprint:
    """Oriented rectangular robot footprint centered at base_footprint."""

    half_length: float = 0.36
    half_width: float = 0.20
    padding: float = 0.0

    @property
    def eff_half_length(self) -> float:
        return self.half_length + self.padding

    @property
    def eff_half_width(self) -> float:
        return self.half_width + self.padding

    @property
    def circumradius(self) -> float:
        return math.hypot(self.eff_half_length, self.eff_half_width)


@dataclass(frozen=True)
class BoxObstacle:
    name: str
    cx: float
    cy: float
    sx: float
    sy: float
    yaw: float = 0.0


@dataclass(frozen=True)
class CylinderObstacle:
    name: str
    cx: float
    cy: float
    radius: float


@dataclass(frozen=True)
class WorldBounds:
    xmin: float
    xmax: float
    ymin: float
    ymax: float


@dataclass
class CollisionCheckResult:
    colliding: bool
    min_clearance_m: float
    colliding_obstacles: List[str] = field(default_factory=list)


def obb_corners(cx: float, cy: float, half_x: float, half_y: float, yaw: float) -> List[Tuple[float, float]]:
    """Return 4 world-frame corners of an oriented bounding box."""
    c = math.cos(yaw)
    s = math.sin(yaw)
    local = [
        (half_x, half_y),
        (half_x, -half_y),
        (-half_x, -half_y),
        (-half_x, half_y),
    ]
    return [(cx + lx * c - ly * s, cy + lx * s + ly * c) for lx, ly in local]


def _obb_axes(yaw: float) -> Tuple[Tuple[float, float], Tuple[float, float]]:
    c = math.cos(yaw)
    s = math.sin(yaw)
    return (c, s), (-s, c)


def _project_corners(corners: Sequence[Tuple[float, float]], axis: Tuple[float, float]) -> Tuple[float, float]:
    dots = [px * axis[0] + py * axis[1] for px, py in corners]
    return min(dots), max(dots)


def obb_vs_obb_clearance(
    cx1: float,
    cy1: float,
    hx1: float,
    hy1: float,
    yaw1: float,
    cx2: float,
    cy2: float,
    hx2: float,
    hy2: float,
    yaw2: float,
) -> float:
    """Compute SAT separation distance between two 2D OBBs.

    Returns > 0 when separated (lower bound / exact axis separation), <= 0 when overlapping.
    Note: for separated boxes whose closest features are corners, SAT axis gap is a tight
    conservative lower bound on Euclidean distance, and exact <= 0 for overlap detection.
    """
    c1 = obb_corners(cx1, cy1, hx1, hy1, yaw1)
    c2 = obb_corners(cx2, cy2, hx2, hy2, yaw2)
    axes = list(_obb_axes(yaw1)) + list(_obb_axes(yaw2))

    max_gap = -math.inf
    for axis in axes:
        min1, max1 = _project_corners(c1, axis)
        min2, max2 = _project_corners(c2, axis)
        gap = max(min1 - max2, min2 - max1)
        if gap > max_gap:
            max_gap = gap
    return max_gap


def obb_vs_circle_clearance(
    rx: float,
    ry: float,
    half_x: float,
    half_y: float,
    ryaw: float,
    cx: float,
    cy: float,
    radius: float,
) -> float:
    """Compute exact signed Euclidean clearance between a 2D OBB and a circle (<= 0 means collision)."""
    dx = cx - rx
    dy = cy - ry
    c = math.cos(-ryaw)
    s = math.sin(-ryaw)
    lx = dx * c - dy * s
    ly = dx * s + dy * c

    clamped_x = max(-half_x, min(half_x, lx))
    clamped_y = max(-half_y, min(half_y, ly))

    if abs(lx) <= half_x and abs(ly) <= half_y:
        penetration = min(half_x - abs(lx), half_y - abs(ly))
        return -(penetration + radius)

    dist_to_rect = math.hypot(lx - clamped_x, ly - clamped_y)
    return dist_to_rect - radius


def obb_vs_bounds_clearance(
    rx: float,
    ry: float,
    half_x: float,
    half_y: float,
    ryaw: float,
    bounds: WorldBounds,
) -> float:
    """Compute signed clearance of robot OBB inside axis-aligned world bounds (<= 0 means outside)."""
    corners = obb_corners(rx, ry, half_x, half_y, ryaw)
    min_c = math.inf
    for x, y in corners:
        c = min(x - bounds.xmin, bounds.xmax - x, y - bounds.ymin, bounds.ymax - y)
        if c < min_c:
            min_c = c
    return min_c


class WorldCollisionModel:
    """Collision geometry checker for a Gazebo world and dynamic obstacles."""

    def __init__(
        self,
        bounds: Optional[WorldBounds],
        static_boxes: Sequence[BoxObstacle],
        static_cylinders: Sequence[CylinderObstacle],
        robot: Optional[RobotFootprint] = None,
    ) -> None:
        self.bounds = bounds
        self.static_boxes = list(static_boxes)
        self.static_cylinders = list(static_cylinders)
        self.robot = robot or RobotFootprint()

    def check_pose(
        self,
        rx: float,
        ry: float,
        ryaw: float,
        dynamic_boxes: Sequence[BoxObstacle] = (),
        dynamic_cylinders: Sequence[CylinderObstacle] = (),
    ) -> CollisionCheckResult:
        hx = self.robot.eff_half_length
        hy = self.robot.eff_half_width
        colliding_names: List[str] = []
        min_clearance = math.inf

        if self.bounds is not None:
            b_clr = obb_vs_bounds_clearance(rx, ry, hx, hy, ryaw, self.bounds)
            min_clearance = min(min_clearance, b_clr)
            if b_clr <= 0.0:
                colliding_names.append('world_bounds')

        for box in list(self.static_boxes) + list(dynamic_boxes):
            clr = obb_vs_obb_clearance(
                rx, ry, hx, hy, ryaw,
                box.cx, box.cy, 0.5 * box.sx, 0.5 * box.sy, box.yaw,
            )
            min_clearance = min(min_clearance, clr)
            if clr <= 0.0:
                colliding_names.append(box.name)

        for cyl in list(self.static_cylinders) + list(dynamic_cylinders):
            clr = obb_vs_circle_clearance(rx, ry, hx, hy, ryaw, cyl.cx, cyl.cy, cyl.radius)
            min_clearance = min(min_clearance, clr)
            if clr <= 0.0:
                colliding_names.append(cyl.name)

        if min_clearance == math.inf:
            min_clearance = 999.0

        return CollisionCheckResult(
            colliding=len(colliding_names) > 0,
            min_clearance_m=min_clearance,
            colliding_obstacles=colliding_names,
        )


def load_world_collision_model(
    world_bounds_yaml: str,
    world_name: str,
    robot: Optional[RobotFootprint] = None,
) -> WorldCollisionModel:
    """Load WorldCollisionModel from go2edu_gazebo/config/world_bounds.yaml."""
    with open(world_bounds_yaml, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}

    worlds = data.get('worlds', {})
    key = world_name if world_name in worlds else f'{world_name}.world'
    if key not in worlds:
        raise KeyError(f"World '{world_name}' not found in {world_bounds_yaml}")

    w = worlds[key]
    b_raw = w.get('bounds')
    bounds = (
        WorldBounds(
            xmin=float(b_raw['xmin']),
            xmax=float(b_raw['xmax']),
            ymin=float(b_raw['ymin']),
            ymax=float(b_raw['ymax']),
        )
        if b_raw
        else None
    )

    boxes: List[BoxObstacle] = []
    cylinders: List[CylinderObstacle] = []
    for obs in w.get('static_obstacles', []):
        otype = str(obs.get('type', '')).strip().lower()
        name = str(obs.get('name', 'unnamed'))
        if otype == 'box':
            boxes.append(
                BoxObstacle(
                    name=name,
                    cx=float(obs['cx']),
                    cy=float(obs['cy']),
                    sx=float(obs['sx']),
                    sy=float(obs['sy']),
                    yaw=float(obs.get('yaw', 0.0)),
                )
            )
        elif otype == 'cylinder':
            cylinders.append(
                CylinderObstacle(
                    name=name,
                    cx=float(obs['cx']),
                    cy=float(obs['cy']),
                    radius=float(obs['radius']),
                )
            )
        else:
            raise ValueError(f"Unsupported static obstacle type '{otype}' in {world_bounds_yaml}")

    return WorldCollisionModel(bounds=bounds, static_boxes=boxes, static_cylinders=cylinders, robot=robot)


def load_dynamic_obstacle_shapes(dynamic_obstacles_yaml: str) -> List[Dict]:
    """Load dynamic obstacle shape metadata in exact PoseArray index order."""
    with open(dynamic_obstacles_yaml, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    return list(data.get('obstacles', []))


def poses_to_dynamic_obstacles(
    specs: Sequence[Dict],
    poses_xy_yaw: Sequence[Tuple[float, float, float]],
) -> Tuple[List[BoxObstacle], List[CylinderObstacle]]:
    """Convert PoseArray (x, y, yaw) tuples into BoxObstacle / CylinderObstacle lists."""
    boxes: List[BoxObstacle] = []
    cylinders: List[CylinderObstacle] = []
    for spec, (x, y, yaw) in zip(specs, poses_xy_yaw):
        shape = str(spec.get('shape', '')).strip().lower()
        name = str(spec.get('name', 'dyn_obs'))
        if shape == 'cylinder':
            cylinders.append(
                CylinderObstacle(name=name, cx=float(x), cy=float(y), radius=float(spec['radius']))
            )
        elif shape == 'box':
            size = spec['size']
            boxes.append(
                BoxObstacle(
                    name=name,
                    cx=float(x),
                    cy=float(y),
                    sx=float(size[0]),
                    sy=float(size[1]),
                    yaw=float(yaw),
                )
            )
    return boxes, cylinders


class CollisionEpisodeTracker:
    """Tracks distinct collision episodes (rising-edge transitions) and minimum clearance."""

    def __init__(self) -> None:
        self.episode_count: int = 0
        self.colliding_samples: int = 0
        self.total_samples: int = 0
        self.min_clearance_m: float = math.inf
        self.obstacles_hit: List[str] = []
        self._in_collision: bool = False

    def update(self, result: CollisionCheckResult) -> None:
        self.total_samples += 1
        self.min_clearance_m = min(self.min_clearance_m, result.min_clearance_m)
        if result.colliding:
            self.colliding_samples += 1
            for name in result.colliding_obstacles:
                if name not in self.obstacles_hit:
                    self.obstacles_hit.append(name)
            if not self._in_collision:
                self.episode_count += 1
                self._in_collision = True
        else:
            self._in_collision = False
