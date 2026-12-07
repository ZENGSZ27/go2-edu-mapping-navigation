"""Go2 EDU automated scenario benchmark, collision checker, and metric computation."""

from go2edu_benchmark.collision_checker import (
    BoxObstacle,
    CollisionCheckResult,
    CylinderObstacle,
    RobotFootprint,
    WorldCollisionModel,
    load_dynamic_obstacle_shapes,
    load_world_collision_model,
)
from go2edu_benchmark.metrics import (
    MotionSample,
    ObstacleTimingSample,
    PoseSample,
    TrialMetrics,
    compute_localization_metrics,
    compute_motion_smoothness,
    compute_obstacle_response_latency_ms,
    compute_path_length,
    detect_non_safety_pauses,
    read_process_tree_rss_mb,
    write_results_csv,
    write_results_json,
)

__all__ = [
    'BoxObstacle',
    'CollisionCheckResult',
    'CylinderObstacle',
    'MotionSample',
    'ObstacleTimingSample',
    'PoseSample',
    'RobotFootprint',
    'TrialMetrics',
    'WorldCollisionModel',
    'compute_localization_metrics',
    'compute_motion_smoothness',
    'compute_obstacle_response_latency_ms',
    'compute_path_length',
    'detect_non_safety_pauses',
    'load_dynamic_obstacle_shapes',
    'load_world_collision_model',
    'read_process_tree_rss_mb',
    'write_results_csv',
    'write_results_json',
]
