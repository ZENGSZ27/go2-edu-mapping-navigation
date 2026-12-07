# Simulation Guide (`go2edu_description` & `go2edu_gazebo`)

## 1. Go2 EDU 12-DOF Quadruped Model

Defined in [go2_edu.urdf.xacro](src/go2edu_description/urdf/go2_edu.urdf.xacro) and [const.xacro](src/go2edu_description/urdf/const.xacro):

- **Actuation**: 12 leg joints (`FL/FR/RL/RR` × `hip, thigh, calf`) controlled via `gazebo_ros2_control` (`joint_group_effort_controller` at 200 Hz) driven by CHAMP quadruped gait controller.
- **Feet**: 4 fixed spherical feet (`<preserveFixedJoint>true</preserveFixedJoint>`, `mu1=mu2=1.0` in `quadruped` mode, **zero wheels**).
- **Simulation Modes**:
  - `sim_mode:=quadruped` *(default)*: full physics-based 12-DOF legged locomotion via CHAMP + `ros2_control`.
  - `sim_mode:=kinematic`: optional `libgazebo_ros_planar_move.so` fallback (`foot_mu=0.01`) for rapid planner/pipeline smoke tests.
- **Onboard Sensors** (`use_sim_time:=true`):
  - **Unitree L1 3D LiDAR** (`lidar` link, 180° roll from CAD `radar`): `/go2edu/lidar/points` (`sensor_msgs/PointCloud2`, 10 Hz, 360×8 rays, range `0.15–15.0 m`, Gaussian noise `0.01 m`).
  - **IMU** (`imu` link): `/imu/data` (`sensor_msgs/Imu`, 100 Hz).
  - **Ground Truth Odometry** (`base` → `world`): `/ground_truth/odom` (`libgazebo_ros_p3d.so`, 50 Hz).

### Verified Stage 1–3 Baseline Physics & Gait (`world_01_empty_room`, `sim_mode:=quadruped`)

From Stage 1–3 verification (`RTF = 0.987`, 2.900s sim / 2.938s wall):
- Forward `(0.30, 0, 0)`: `dx_body = +0.833 m`
- Backward `(-0.20, 0, 0)`: `dx_body = -0.109 m`
- Lateral `(0, 0.18, 0)`: `dy_body = +0.268 m`
- In-place yaw `(0, 0, 0.55)`: `dyaw = +0.983 rad` (settling `|wz| = 0.005 rad/s` on stop)
- Stability (1043 samples): `max|roll| = 0.1506 rad`, `max|pitch| = 0.1539 rad`, `z ∈ [0.2097, 0.2422] m`.

---

## 2. Deterministic Gazebo Worlds

All 5 worlds include `libgazebo_ros_state.so` (`/gazebo/set_entity_state`) and corresponding static bounding boxes/cylinders in [world_bounds.yaml](src/go2edu_gazebo/config/world_bounds.yaml):

| World | Dimensions | Features |
| :--- | :--- | :--- |
| `world_01_empty_room.world` | 12 m × 10 m | Enclosed room with 4 corner pillars (`r = 0.35 m`) |
| `world_02_indoor_corridor.world` | 16 m × 12 m | Central corridor (`±1.6 m` walls, 1.8 m doorways) connecting N/S divided rooms |
| `world_03_static_obstacles.world` | 14 m × 10 m | Partitions, crates, tables, chairs, cylinders |
| `world_04_narrow_passage.world` | 14 m × 10 m | Gate 1 (`1.00 m` gap at `x=2.0`), Gate 2 (`0.85 m` gap at `x=4.5`), west chicane (`1.00 m`) |
| `world_05_dynamic_obstacles.world` | 14 m × 10 m | 4 landmark pillars + 4 scripted moving obstacles |

---

## 3. Dynamic Obstacle Manager

[dynamic_obstacle_manager.py](src/go2edu_gazebo/scripts/dynamic_obstacle_manager.py) drives the 4 named entities in [dynamic_obstacles.yaml](src/go2edu_gazebo/config/dynamic_obstacles.yaml) at `20 Hz` using deterministic sinusoidal trajectories `p(t) = center + amplitude * sin(2πt / period + phase)` and publishes ground-truth poses on `/go2edu/sim/obstacles_gt` (`geometry_msgs/PoseArray`):

| Entity Name | Shape | Center `(x, y)` | Amplitude `(ax, ay)` | Period (s) |
| :--- | :--- | :--- | :--- | :--- |
| `dyn_obs_lateral` | Cylinder (`r=0.28 m`) | `[2.5, 0.0]` | `[0.0, 2.0]` | `26.0` |
| `dyn_obs_longitudinal` | Box (`0.55×0.55 m`) | `[3.3, -1.8]` | `[1.7, 0.0]` | `24.0` |
| `dyn_obs_crossing_1` | Cylinder (`r=0.25 m`) | `[0.5, 1.0]` | `[2.5, -1.5]` | `32.0` |
| `dyn_obs_crossing_2` | Box (`0.50×0.50 m`) | `[0.5, -0.5]` | `[2.5, 2.0]` | `34.0` |

### Launch Commands

```bash
# Headless quadruped simulation
bash scripts/start_simulation.sh --headless --world world_01_empty_room

# Headless full bringup simulation (with sensor/state/safety/motion_adapter/system_monitor)
ros2 launch go2edu_bringup simulation.launch.py gui:=false rviz:=false world:=world_05_dynamic_obstacles
```
