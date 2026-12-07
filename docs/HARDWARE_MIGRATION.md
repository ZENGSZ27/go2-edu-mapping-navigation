# Hardware Migration Guide (Unitree Go2 EDU Physical Deployment)

> **Hardware Unlock Status**: `backend:=simulation` remains the safe default in `sport_bridge_node` (`allow_hardware_tx: false`). Real-robot launches (`real_robot.launch.py`, `start_real_mapping.sh`, `start_real_navigation.sh`) unlock `backend:=hardware` with `allow_hardware_tx:=true`, conservative velocity bounds (`vx_min=-0.20, vx_max=0.30, vy_max=0.15, wz_max=0.50`), `0.50 s` watchdog `StopMove (1003)`, and strict `/lowcmd` refusal.

---

## 1. Sim-to-Real Interface Mapping

| Subsystem | Simulation Implementation | Physical Go2 EDU Target (`unitree_ros2` / `unitree_sdk2`) |
| :--- | :--- | :--- |
| **Velocity Command Output** | `sport_bridge_node` (`backend:=simulation`) → `/go2edu/cmd_vel_backend` → `go2edu_motion_adapter` → `/cmd_vel` → CHAMP | `sport_bridge_node` (`backend:=hardware`, when unlocked) → `/api/sport/request` (`api_id=1008` Move `{x, y, z}`, `1003` StopMove, `1002` BalanceStand, `1001` Damp) |
| **LiDAR PointCloud** | Gazebo `unitree_lidar_l1` → `/go2edu/lidar/points` (`PointCloud2`, 10 Hz) | Unitree L1 ROS 2 driver (`utlidar_cloud_deskewed` or `utlidar_cloud`) remapped to `/go2edu/lidar/points` + calibrated `base -> lidar` static TF |
| **Odometry & State** | `/ground_truth/odom` → `state_adapter_node` → `/odom` + `odom->base_footprint->base` | Unitree SportModeState (`/sportmodestate` or `/lf/sportmodestate`) + IMU (`imu_sensor` → `/utlidar/imu` / `/imu/data`) fused via EKF / `state_adapter_node` |
| **Safety Arbiter** | `safety_arbiter_node` on `/cmd_vel_monitored` → `/cmd_vel_safe` | Keep `safety_arbiter_node` unchanged upstream of `sport_bridge_node`; wire hardware E-stop button to `/go2edu/safety/estop` |

---

## 2. Unitree SportClient API Mapping

Defined in [sport_interface.py](src/go2edu_sport_bridge/go2edu_sport_bridge/sport_interface.py):

- `API_ID_DAMP = 1001`
- `API_ID_BALANCESTAND = 1002`
- `API_ID_STOPMOVE = 1003` (`parameter: ""`)
- `API_ID_MOVE = 1008` (`parameter: '{"x": <vx>, "y": <vy>, "z": <wz>}'`)

---

## 3. Pre-Deployment Checklist on Real Hardware

1. **DDS & Network Isolation**: Set `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` (or matching Unitree robot DDS domain/interface) on the onboard Orin/NUC, keeping `ROS_LOCALHOST_ONLY=0` only on the dedicated robot Ethernet subnet.
2. **Coordinate & Extrinsic Calibration**: Verify `base -> lidar` extrinsic roll/pitch/yaw (`180°` roll in simulation URDF) and `lidar_processor_node` body-box rejection (`body_box_half_x: 0.42`, `body_box_half_y: 0.26`) against physical sensor mounting.
3. **Conservative Velocity Limits**: Start hardware tests with `vx_max <= 0.30 m/s`, `vy_max <= 0.15 m/s`, `wz_max <= 0.50 rad/s` and verify `/go2edu/safety/estop` and `0.50 s` LiDAR timeout stop with the robot suspended on a test stand before floor trials.
4. **Real-Robot One-Click Commands (`Ubuntu-22.04` / CycloneDDS)**:
   ```bash
   bash scripts/start_real_mapping.sh
   bash scripts/save_real_map.sh go2_real_room
   bash scripts/start_real_navigation.sh maps/go2_real_room.yaml
   bash scripts/real_estop.sh
   ```
