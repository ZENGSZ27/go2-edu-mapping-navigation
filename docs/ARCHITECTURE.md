# System Architecture

## 1. High-Level Data & Control Flow

```
                       +-------------------------------+
                       |   Gazebo Classic 11 (ODE)     |
                       |  Go2 EDU 12-DOF + L1 + IMU    |
                       +---+-----------+-----------+---+
                           |           |           |
       /go2edu/lidar/points|  /imu/data|           |/ground_truth/odom
                           v           |           v
          +----------------+---+       |   +-------+----------------+
          | go2edu_sensor_     |       |   | go2edu_state_adapter   |
          | adapter            |       |   | state_adapter_node     |
          | - lidar_processor  |       |   +---+--------+-----------+
          | - dyn_obs_tracker  |       |       |        |
          +----+----------+----+       |       |/odom   |TF: odom->base_footprint->base
               |          |            |       |        |
          /scan|          |/go2edu/    v       v        v
               |          |obstacles/ +-----------------+
               |          |dynamic*   | SLAM / AMCL     |
               |          +---------->| TF: map -> odom |
               |                      +--------+--------+
               v                               |
      +--------+-------------------------------+--------+
      |               Nav2 Navigation Stack             |
      |  planner_server (Smac2D / Navfn)                |
      |  bt_navigator (continuous_nav_bt.xml, 1.0 Hz)   |
      |  controller_server (MPPI Omni / Diff / RPP)     |
      +------------------------+------------------------+
                               | /cmd_vel_nav
                               v
      +------------------------+------------------------+
      | Nav2 velocity_smoother (20 Hz) -> /cmd_vel_smoothed
      +------------------------+------------------------+
                               v
      +------------------------+------------------------+
      | Nav2 collision_monitor (PolygonStop/Slow)       |
      +------------------------+------------------------+
                               | /cmd_vel_monitored
                               v
      +------------------------+------------------------+
      | go2edu_safety / safety_arbiter_node (50 Hz)     |
      |  - Scan cone hysteresis (stop 0.42m, slow 0.62m)|
      |  - Joint CPA velocity-aware dynamic evasion    |
      |  - 0.50 s sensor freshness watchdog             |
      |  - /go2edu/safety/estop & release_estop         |
      +------------------------+------------------------+
                               | /cmd_vel_safe
                               v
      +------------------------+------------------------+
      | go2edu_sport_bridge / sport_bridge_node         |
      |  - backend:=simulation ONLY                     |
      |  - hardware TX (/api/sport/request, /lowcmd)    |
      |    strictly blocked (HardwareBackendDisabled)   |
      +------------------------+------------------------+
                               | /go2edu/cmd_vel_backend
                               v
      +------------------------+------------------------+
      | go2edu_sim_control / go2edu_motion_adapter (50Hz)|
      |  - Elliptic envelope clamp                      |
      |  - Turn-arc linear speed blending               |
      |  - S-curve jerk/accel limiter & feedforward     |
      |  - 0.40s timeout & /go2edu/motion/diagnostics   |
      +------------------------+------------------------+
                               | /cmd_vel
                               v
      +------------------------+------------------------+
      | CHAMP quadruped_controller -> ros2_control      |
      |  (200 Hz joint_group_effort_controller, 12 DOF) |
      +-------------------------------------------------+
```

---

## 2. TF Tree & Single-Broadcaster Invariants

Every transform edge has **strictly one** active publisher:

| Parent Frame | Child Frame | Broadcaster | Rate | Notes |
| :--- | :--- | :--- | :--- | :--- |
| `map` | `odom` | `amcl` **or** `slam_toolbox` | 20–50 Hz | Selected by `localization_mode:=amcl\|slam_toolbox` (`mapping` uses `slam_toolbox`) |
| `odom` | `base_footprint` | `state_adapter_node` | 50 Hz | Derived from `/ground_truth/odom` (plus optional `odom_noise_enabled` drift model); CHAMP `publish_odom_tf` is forced `false` |
| `base_footprint` | `base` | `state_adapter_node` | 50 Hz | Carries body `z` height and roll/pitch orientation (`odom->base_footprint` remains planar) |
| `base` | `radar` → `lidar`, `imu`, 12 leg links, 4 feet | `robot_state_publisher` | Static / `/joint_states` | `lidar` frame includes `180°` roll relative to CAD `radar` |

---

## 3. Core Topics & Services

| Topic / Service | Type | Rate | Producer → Consumer |
| :--- | :--- | :--- | :--- |
| `/go2edu/lidar/points` | `sensor_msgs/PointCloud2` | 10 Hz | Gazebo `unitree_lidar_l1` → `lidar_processor_node`, `dynamic_obstacle_tracker_node` |
| `/scan` | `sensor_msgs/LaserScan` | 10 Hz | `lidar_processor_node` → `slam_toolbox`, `amcl`, Nav2 costmaps, `collision_monitor`, `safety_arbiter` |
| `/imu/data` | `sensor_msgs/Imu` | 100 Hz | Gazebo `imu_sensor` → `lidar_processor_node` (health), `system_monitor` |
| `/ground_truth/odom` | `nav_msgs/Odometry` | 50 Hz | Gazebo `libgazebo_ros_p3d.so` → `state_adapter_node`, `go2edu_benchmark` |
| `/odom` | `nav_msgs/Odometry` | 50 Hz | `state_adapter_node` → Nav2, `go2edu_motion_adapter`, `system_monitor` |
| `/go2edu/sim/obstacles_gt` | `geometry_msgs/PoseArray` | 20 Hz | `dynamic_obstacle_manager.py` → `go2edu_benchmark` |
| `/go2edu/obstacles/dynamic` | `visualization_msgs/MarkerArray` | 10 Hz | `dynamic_obstacle_tracker_node` → RViz / diagnostics |
| `/go2edu/obstacles/dynamic_info` | `std_msgs/String` (JSON) | 10 Hz | `dynamic_obstacle_tracker_node` |
| `/go2edu/health/sensors` | `std_msgs/String` (JSON) | 10 Hz | `lidar_processor_node` |
| `/go2edu/health/system` | `std_msgs/String` (JSON) | 1 Hz | `system_monitor.py` → `go2edu_benchmark` |
| `/go2edu/localization/error` | `std_msgs/String` (JSON) | 10 Hz | `state_adapter_node` |
| `/go2edu/safety/status` | `std_msgs/String` (JSON) | 10 Hz | `safety_arbiter_node` → `go2edu_motion_adapter`, `system_monitor` |
| `/go2edu/motion/diagnostics` | `std_msgs/String` (JSON) | 10 Hz | `go2edu_motion_adapter` → `system_monitor`, `go2edu_benchmark` |
| `/go2edu/safety/estop` | `std_srvs/srv/Trigger` | On demand | Latches `ESTOP` and locks `/cmd_vel_safe` to zero |
| `/go2edu/safety/release_estop` | `std_srvs/srv/Trigger` | On demand | Releases `ESTOP` lock |

---

## 4. Velocity & Kinematic Envelope Consistency

All layers share aligned Go2 EDU quadruped stability bounds:

| Layer | `vx` [min, max] (m/s) | `vy` max (m/s) | `wz` max (rad/s) | Key Constraints |
| :--- | :--- | :--- | :--- | :--- |
| Nav2 MPPI (`nav2_mppi_omni.yaml`) | `[-0.20, 0.40]` | `0.18` | `0.70` | `batch_size=600`, `time_steps=35`, `model_dt=0.08`, `12.5 Hz` |
| Nav2 `velocity_smoother` | `[-0.20, 0.40]` | `0.18` | `0.70` | `max_accel=[1.10, 0.80, 1.80]`, `max_decel=[-1.60, -1.20, -2.40]` |
| `go2edu_safety / safety_arbiter_node (50 Hz)` | `[-0.25, 0.42]` | `0.20` | `0.75` | `front_cone_half_deg=17.0`, `stop=0.42m`, `slow=0.62m`, `omni_stop=0.22m`, `sensor_timeout=0.50s` |
| `sport_bridge_node` | `[-0.25, 0.42]` | `0.20` | `0.75` | Simulation router only; NaN/Inf sanitized |
| `go2edu_motion_adapter` | `[-0.25, 0.42]` | `0.20` | `0.75` | Elliptic coupling (`rot_coupling_weight=0.35`), jerk `[6.0, 4.5, 10.0]` |
| CHAMP `gait.yaml` | `0.45` | `0.25` | `0.80` | `nominal_height=0.225`, `swing_height=0.05`, `com_x_translation=0.021` |
