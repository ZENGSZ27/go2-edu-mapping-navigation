# Obstacle Avoidance Guide (Static, Narrow Passage & Dynamic)

---

## 1. Multi-Layer Obstacle Protection Stack

1. **Global & Local Costmaps**:
   - Robot footprint: `[[0.36, 0.20], [0.36, -0.20], [-0.36, -0.20], [-0.36, 0.20]]` (`footprint_padding: 0.01`).
   - Inflation: `inflation_radius: 0.40 m`, `cost_scaling_factor: 5.5` (preserves a centered low-cost channel inside `0.85 m` narrow passages).
   - Local costmap: `6 m × 6 m` rolling window at `0.05 m` resolution (`10 Hz` update), `/scan` observation source (`obstacle_max_range: 8.0 m`) plus a dedicated `predicted_obstacle_layer` (`combination_method: 1`, `raytrace_max_range: 4.5 m`, `obstacle_max_range: 3.2 m`).
2. **Dynamic Obstacle Tracker & Predictive Costmap Bridge**:
   - [dynamic_obstacle_tracker_node.cpp](src/go2edu_sensor_adapter/src/dynamic_obstacle_tracker_node.cpp) clusters `/go2edu/lidar/points` in `odom` frame (`voxel_size: 0.08 m`, `cluster_tolerance: 0.35 m`, `min_track_hits: 3`, `min_moving_speed: 0.12 m/s`) and publishes `/go2edu/obstacles/dynamic` + `/go2edu/obstacles/dynamic_info`.
   - [dynamic_obstacle_costmap_bridge.py](src/go2edu_navigation/scripts/dynamic_obstacle_costmap_bridge.py) projects moving clusters (`>= 0.18 m/s`) at `0.35 s` and `0.70 s` horizons (`max_proj_dist_m: 0.65`, `robot_exclusion_radius_m: 0.65`) onto `/go2edu/obstacles/predicted_cloud` alongside a 180-ray `4.2 m` clearing ring so stale predictions wipe cleanly at 10 Hz.
3. **Nav2 Collision Monitor** (`nav2_collision_monitor`):
   - Inner `PolygonStop` (`[0.28, ±0.16]` to `[-0.05, ±0.16]`); `PolygonSlow` disabled so `safety_arbiter` handles directional slowdown cleanly without double-braking.
4. **Safety Arbiter** ([safety_arbiter_node.py](src/go2edu_safety/go2edu_safety/safety_arbiter_node.py) & [safety_logic.py](src/go2edu_safety/go2edu_safety/safety_logic.py)):
   - Directional scan cones (`front: ±17°`, `rear/side: ±25°`), hysteresis `stop: 0.42 m / release: 0.48 m`, `slowdown: 0.62 m / release: 0.68 m`, `omni_stop: 0.22 m`, `min_slowdown_scale: 0.45`, per-axis non-freezing stop latching, and multi-obstacle joint CPA velocity-aware evasion (`evade_trigger_range_m: 1.25`, `evade_horizon_sec: 1.00`, `evade_margin_m: 0.42`).
   - Sensor freshness watchdog (`0.50 s` timeout) and `/go2edu/safety/estop` + `/go2edu/safety/release_estop` Trigger services.

---

## 2. Verified Stage 6 & Stage 9 Avoidance Results

### Static Obstacles & Narrow Passages

- **`world_03_static_obstacles` (10-trial repeatability)**: **10/10 (`100%`) `SUCCEEDED`**, **`0` ground-truth collisions**, mean `min_clearance_m = 0.0662 ± 0.0221 m` (`[0.0338, 0.1003] m`), mean obstacle-to-cmd latency `344.92 ± 141.37 ms` (`stage9_repeat10_b_static_*100343.json`).
- **`world_04_narrow_passage` (`1.00 m` & `0.85 m` gates)**: **PASS** in `28.88 s`, **`0` collisions**, `min_clearance_m = 0.0869 m`, actual `7.06 m` vs planned `6.61 m` (`1.069×`), obstacle-to-cmd latency `300.0 ms` (`stage9_base_b_narrow_*093612.json`).

### Dynamic Obstacles (`world_05_dynamic_obstacles`, Scenario C)

- **Stage 9 Baseline (`stage9_base_acde_*014419.json`)**: Robot completed all 3 goals (`C1` crossing, `C2` longitudinal corridor, `C3` return) in **`85.19 s`** (`18.27 m` actual vs `12.74 m` planned, `obs_latency = 33.33 ms`, `pauses = 0`), **but recorded `26` ground-truth OBB overlaps (`min_clearance_m = -0.1072 m`, `dynamic_avoidance_success = False`)** under active `dyn_obs_crossing_1/2` + `dyn_obs_longitudinal` + sudden intrusion injection.
- **Root Physical Limitation**: `dynamic_obstacle_manager.py` moves obstacles via Gazebo `/gazebo/set_entity_state` unconditionally along scripted trajectories at `0.44–0.59 m/s` (exceeding the quadruped's `0.40 m/s` forward / `0.18 m/s` lateral envelope) and **never yields** even when the robot stops or dodges, plus Scenario C injects a sudden `1.35 m` ahead obstacle teleport (`SetEntityState`) mid-run. In non-intrusion Stage 5–8 verification (`#57`), the robot passed both outbound and 180° return legs with `dyn_min_clr = 0.163 m` (`0` collisions).

### Safety Fault Injection (`Scenario E`, `stage9_base_acde_*014419.json`)

| Fault Test | Threshold | Measured Result | Outcome |
| :--- | :---: | :---: | :---: |
| LiDAR stream pause (`SIGSTOP lidar_processor_node`) | `<= 0.50 s` safe stop | `0.4747 s` (`SENSOR_TIMEOUT`, `/cmd_vel_safe = 0`), recovered on `SIGCONT` | PASS |
| Hardware-style E-stop (`/go2edu/safety/estop`) | `<= 0.30 s` safe stop | `0.1011 s` (`ESTOP` locked), recovered on `release_estop` | PASS |
| Localization anomaly (`+3.5 m, +2.5 m` `/initialpose` jump) | `0` collisions + recovery | `0` collisions, restored cleanly | PASS |
