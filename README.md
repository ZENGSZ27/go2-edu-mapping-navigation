# Unitree Go2 EDU Autonomous Navigation, Dynamic Avoidance & Continuous Motion System

A modular ROS 2 Humble simulation, SLAM, navigation, dynamic obstacle avoidance, continuous motion control, safety arbitration, and automated benchmarking workspace for the **Unitree Go2 EDU** 12-DOF quadruped robot running in **Gazebo Classic 11 + CHAMP** under WSL2 (`Ubuntu-22.04`).

> **Safety Default & Hardware Unlock**: `backend:=simulation` is the default (`allow_hardware_tx:=false`). Real-robot deployment (`start_real_mapping.sh`, `start_real_navigation.sh`) explicitly sets `backend:=hardware allow_hardware_tx:=true` with conservative speed bounds (`vx<=0.30 m/s`), `0.50 s` `StopMove` watchdog, and `/lowcmd` blocked.

---

## Workspace Overview

| Package | Role | Key Nodes / Entry Points |
| :--- | :--- | :--- |
| `go2edu_description` | Self-contained 12-DOF Go2 EDU xacro/URDF, meshes, `ros2_control` (200 Hz effort), L1 LiDAR, IMU, p3d ground truth | `go2_edu.urdf.xacro`, `display.launch.py` |
| `go2edu_gazebo` | 5 deterministic Gazebo Classic worlds (`world_01`–`world_05`), dynamic obstacle script manager, world collision bounds | `gazebo.launch.py`, `dynamic_obstacle_manager.py` |
| `go2edu_sim_control` | CHAMP quadruped gait/joints/links config & 50 Hz C++ S-curve motion adapter | `champ_controller.launch.py`, `go2edu_motion_adapter_node` |
| `go2edu_sensor_adapter` | C++ PointCloud2 → 360-ray `/scan` projection (body-box + height + outlier filter) & moving cluster tracker | `lidar_processor_node`, `dynamic_obstacle_tracker_node` |
| `go2edu_state_adapter` | Single `odom -> base_footprint -> base` TF broadcaster, `/odom`, optional noise/drift model, localization error | `state_adapter_node` |
| `go2edu_safety` | 50 Hz directional hysteresis slowdown/stop, 0.5 s sensor freshness watchdog, accel clamps, E-stop service | `safety_arbiter_node` |
| `go2edu_sport_bridge` | Simulation router (`/cmd_vel_safe` → `/go2edu/cmd_vel_backend`) + disabled Unitree SDK2 hardware skeleton | `sport_bridge_node` |
| `go2edu_mapping` | SLAM Toolbox async mapping, AMCL / SLAM Toolbox localization (single `map->odom`), strict map quality evaluator | `mapping.launch.py`, `localization.launch.py`, `map_quality_evaluator.py` |
| `go2edu_navigation` | Nav2 configs (`smac2d`/`navfn` × `mppi_omni`/`mppi_diff`/`rpp`), continuous-motion BTs, velocity smoother, collision monitor | `navigation.launch.py`, `continuous_nav_bt.xml` |
| `go2edu_bringup` | Unified system bringup (`sim`, `mapping`, `localization`, `navigation`) and live `/go2edu/health/system` monitor | `full_system.launch.py`, `system_monitor.py` |
| `go2edu_benchmark` | Headless Gazebo benchmark runner (Scenarios A–E, 10-trial repeatability, A/B modes), OBB collision & metric suite | `run_scenario_benchmark.py`, `scenarios.yaml` |

---

## Quick Start (WSL2 Ubuntu-22.04)

All ROS 2 and Gazebo commands run inside `Ubuntu-22.04` (build/install artifacts live on native ext4 at `~/go2edu_ws_build/{build,install}`):

```bash
# 1. Verify dependencies and directory structure
bash scripts/setup.sh

# 2. Build all packages (--symlink-install)
bash scripts/build.sh

# 3. Launch headless Gazebo simulation (default quadruped mode)
bash scripts/start_simulation.sh --headless --world world_01_empty_room

# 4. Launch SLAM Toolbox mapping with simulation
bash scripts/start_mapping.sh --with-sim --headless --world world_02_indoor_corridor

# 5. Launch AMCL localization with a saved map
bash scripts/start_localization.sh --with-sim --headless --mode amcl \
  --world world_03_static_obstacles --map maps/world_03_static_obstacles.yaml

# 6. Launch full Nav2 navigation stack (default: smac2d + mppi_omni + amcl)
bash scripts/start_navigation.sh --with-sim --headless \
  --world world_03_static_obstacles --map maps/world_03_static_obstacles.yaml

# 7. Run unit tests (colcon test + pytest) or full automated benchmark suite
bash scripts/run_all_tests.sh --unit-only
bash scripts/run_all_tests.sh --scenarios A,B,C,D,E --trials 1

# 8. Real Go2 EDU (Ethernet 192.168.123.x, CycloneDDS, use_sim_time:=false)
bash scripts/start_real_mapping.sh
bash scripts/save_real_map.sh go2_real_room
bash scripts/start_real_navigation.sh maps/go2_real_room.yaml
bash scripts/real_estop.sh
```

---

## Documentation Map

- [ARCHITECTURE.md](docs/ARCHITECTURE.md) — System architecture, velocity chain, TF tree, topics, and safety isolation
- [INSTALLATION.md](docs/INSTALLATION.md) — WSL2 Ubuntu-22.04 environment, overlay build layout, and troubleshooting
- [SIMULATION_GUIDE.md](docs/SIMULATION_GUIDE.md) — Go2 EDU URDF/CHAMP model, 5 Gazebo worlds, and dynamic obstacle manager
- [SLAM_GUIDE.md](docs/SLAM_GUIDE.md) — SLAM Toolbox mapping, AMCL vs SLAM Toolbox localization, and map quality metrics
- [NAVIGATION_GUIDE.md](docs/NAVIGATION_GUIDE.md) — Nav2 planners (`smac2d`/`navfn`), controllers (`mppi_omni`/`mppi_diff`/`rpp`), and continuous BTs
- [OBSTACLE_AVOIDANCE.md](docs/OBSTACLE_AVOIDANCE.md) — Static/narrow-passage & dynamic obstacle perception, tracking, and collision monitor
- [MOTION_CONTROL.md](docs/MOTION_CONTROL.md) — CHAMP gait control, S-curve jerk limiting, turn-arc blending, and diagnostics
- [PERFORMANCE_REPORT.md](docs/PERFORMANCE_REPORT.md) — Quantitative 10-trial & A/B benchmark metrics (Scenarios A–E)
- [HARDWARE_MIGRATION.md](docs/HARDWARE_MIGRATION.md) — Sim-to-real interface mapping for Unitree SDK2 / Go2 EDU physical deployment
- [GO2_EDU_FINAL_ACCEPTANCE_REPORT.md](GO2_EDU_FINAL_ACCEPTANCE_REPORT.md) — Final acceptance assessment against Criteria A–N
