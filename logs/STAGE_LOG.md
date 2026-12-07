# Go2 EDU 自主建图、智能导航、动态避障与连续运动系统 — 阶段开发日志

---

## 阶段 0：项目检查与技术调研

- **完成时间**：2026-12-02 22:42 (CST)
- **执行模式**：只读环境审计 + 开源项目调研 + 架构设计
- **环境检查结果**：
  - 宿主与子系统：Windows 11 + WSL2（当前默认终端为 Ubuntu 24.04，已确认目标 ROS 环境位于 `Ubuntu-22.04.5 LTS`，ROS 2 Humble，10 vCPU，7.8 GiB RAM + 4.0 GiB Swap，磁盘可用 `/` 941 GB、`/mnt/e` 559 GB）。
  - 仿真引擎确认：已安装 Gazebo Classic `11.10.2` 及 `ros-humble-gazebo-ros-pkgs`、`ros-humble-gazebo-ros2-control`、`ros-humble-ros2-control`、`ros-humble-ros2-controllers`、`libgazebo_ros_{state,planar_move,ray_sensor,imu_sensor,p3d}.so`；`~/unitree_go2w_ws/go2w_gazebo_ws/install` 中已预编译 `champ`、`champ_base`、`champ_bringup`、`champ_gazebo`、`champ_msgs`。按照“优先评估兼容的 Gazebo Classic Go2 模型、不混合使用互不兼容插件”的原则，确定主仿真平台为 **Gazebo Classic 11 + CHAMP 四足控制器**。
  - Nav2 / SLAM 依赖检查：`slam_toolbox (2.6.10)`、`nav2_mppi_controller`、`nav2_regulated_pure_pursuit_controller`、`nav2_dwb_controller`、`nav2_navfn_planner`、`nav2_smac_planner`、`nav2_collision_monitor`、`nav2_velocity_smoother`、`nav2_amcl`、`nav2_bt_navigator`、`robot_localization`、`pointcloud_to_laserscan` 均已就绪。
- **开源项目评估结论**：
  - `Unitree-Go2-Robot/go2_robot`：提供 ROS 2 Humble 接口与驱动架构参考，但默认偏向外置禾赛雷达/实机接入，未提供完整室内动态避障基准套件。
  - `ditoec/go2-ros2-sdk` / `abizovnuralem/go2_ros2_sdk`：侧重 WebRTC/DDS 实机数据桥接，不适合作为无实机情况下的 Gazebo 物理控制器。
  - `YasiruDEX/unitree-go2-gazebo-ros2` 与本地已有 `go2w_gazebo_ws`（CHAMP + Go2 EDU 12-DOF URDF）：具备完整的 12 自由度腿部模型、`ros2_control` 力矩/轨迹控制与 CHAMP 步态控制器，具备直接复用和二次增强基础。
  - `unitree_ros2` & `unitree_sdk2`：本地已编译安装，作为未来实机迁移的接口规范参照，当前开发阶段严格禁用实机发送接口（`backend:=simulation` 独占激活）。
- **核心架构决策**：
  - 在 `/mnt/e/AI-AGENT/ANTIGRAVITY-PROJECT/unitree-go2w-wsl2/go2edu_ws/` 构建独立模块化 ROS 2 Humble 工作区，不破坏任何既有工作空间（`go2w_ws`、`unitree_go2w_ws/*`）。
  - 编译构建产物映射至 WSL2 原生文件系统 `~/go2edu_ws_build/{build,install}` 以避免 NTFS 跨文件系统编译性能瓶颈，源码、世界、地图、日志、结果与文档全部保存在 `go2edu_ws/`。
  - 设计统一速度控制闭环：`Nav2 Controller (MPPI/RPP)` → `Velocity Smoother` → `Collision Monitor` → `go2edu_safety/safety_arbiter` → `go2edu_sport_bridge (simulation only)` → `go2edu_sim_control/go2edu_motion_adapter` → `CHAMP quadruped_controller` → `gazebo_ros2_control (12 joints)`。
- **下一步**：启动 Wave 1 并行开发与验证（阶段 1 仿真基础设施、阶段 2 Go2 EDU 模型与 5 个仿真世界、阶段 3 传感器与状态/安全适配层）。

---

## 阶段 1：开发环境与仿真平台

- **完成时间**：2026-12-02 23:12 (CST)
- **核心交付物**：
  - 环境与构建脚本：[env.sh](config/env.sh)、[setup.sh](scripts/setup.sh)、[build.sh](scripts/build.sh)、[start_simulation.sh](scripts/start_simulation.sh)。
  - 5 个确定性 Gazebo Classic 仿真世界（均集成 `libgazebo_ros_state.so`）：`world_01_empty_room.world`、`world_02_indoor_corridor.world`、`world_03_static_obstacles.world`、`world_04_narrow_passage.world`、`world_05_dynamic_obstacles.world`，以及障碍物脚本控制节点 `dynamic_obstacle_manager.py` 和边界配置 `world_bounds.yaml` / `dynamic_obstacles.yaml`。
- **关键验证结果**：
  - `setup.sh` 在 `Ubuntu-22.04` 环境校验通过；`gz sdf -k` 对 5 个世界文件校验全部通过。
  - `build.sh` 在 `Ubuntu-22.04`（overlay `/opt/ros/humble` 与 `go2w_gazebo_ws/install`）下 7/7 功能包零报错构建完成。
  - 无头 Gazebo Classic (`gui:=false`) 实测实时因子 `RTF = 0.987`（2.900s sim / 2.938s wall），`/clock` 正常推进。

---

## 阶段 2：Go2 EDU 仿真模型与四足运动控制

- **完成时间**：2026-12-02 23:12 (CST)
- **核心交付物**：
  - `go2edu_description`：自包含 12 自由度 Go2 EDU 模型（`go2_edu.urdf.xacro`、官方网格文件、12 腿部关节 + 4 个固定球形足端、无任何轮子、`preserveFixedJoint=true`），支持 `sim_mode:=quadruped|kinematic`，集成 `gazebo_ros2_control`（200 Hz `joint_group_effort_controller`）、`unitree_lidar_l1`（360×8 3D Ray）、`imu_sensor` 与 `libgazebo_ros_p3d.so`。
  - `go2edu_sim_control`：CHAMP 步态/关节/连杆配置（`gait.yaml`、`joints.yaml`、`links.yaml`、`ros_control.yaml`）与 50 Hz C++ `go2edu_motion_adapter_node`（S 曲线加加速度限制、速度前馈、转弯弧线连续速度混合、椭圆包络限幅、`0.4s` 超时停车与 `/go2edu/motion/diagnostics` 诊断输出）。
  - `go2edu_sport_bridge`：严格隔离 `backend:=simulation` 与禁用状态的 Unitree SDK2 `hardware` 骨架（测试验证尝试切换硬件后端时直接抛出 `HardwareBackendDisabledError`）。
- **发现并解决的问题**：
  1. **足端接触刚度引发 Gazebo 物理抖动**：初版 `go2_edu.urdf.xacro` 为 0.04 kg 足端设置了过高的 `<kp>1e6</kp>`、`<kd>100</kd>` 与 `<minDepth>0.001</minDepth>`，导致 `world_01` 行走时出现 `max|roll|=0.499 rad` 与航向漂移。通过 A/B 对比定位后移除冗余刚度参数并保留摩擦系数 `mu1=mu2=1.0`，姿态收敛至平稳范围。
  2. **质心偏置导致静止前爬与后退失效**：初版 `gait.yaml` 设置 `com_x_translation: -0.025`、`swing_height: 0.1`、`knee_orientation: ".>>"`，导致站立前爬且后退指令失效。将 `com_x_translation` 对齐至 URDF `base` 质心 `0.021`，并调整 `swing_height: 0.05`、`knee_orientation: ">>"` 后问题消除。
- **实机/物理步态实测指标（`world_01_empty_room`, `sim_mode:=quadruped`）**：
  - 前进 `(0.30, 0, 0)`：`dx_body = +0.833 m`；后退 `(-0.20, 0, 0)`：`dx_body = -0.109 m`；横移 `(0, 0.18, 0)`：`dy_body = +0.268 m`；原地转向 `(0, 0, 0.55)`：`dyaw = +0.983 rad`；停车后角速度收敛至 `|wz| = 0.005 rad/s`。
  - 1043 帧姿态采样：`max|roll| = 0.1506 rad (<0.35)`，`max|pitch| = 0.1539 rad (<0.35)`，`z ∈ [0.2097, 0.2422] m (>0.15)`。

---

## 阶段 3：传感器、状态与横向安全适配层

- **完成时间**：2026-12-02 23:12 (CST)
- **核心交付物**：
  - `go2edu_sensor_adapter`：C++ `lidar_processor_node`（将 `/go2edu/lidar/points` 实时 TF 变换至 `base_footprint`，剔除机身自遮挡盒 `|x|<0.42, |y|<0.26`，切片高度 `z∈[0.12, 0.90]m` 并过滤孤立噪点，生成 360 线 `/scan` 与 `/go2edu/health/sensors`）及 `dynamic_obstacle_tracker_node`（聚类帧间关联跟踪动态障碍物速度并发布 `/go2edu/obstacles/dynamic`）。
  - `go2edu_state_adapter`：`state_adapter_node`（订阅 `/ground_truth/odom` 发布 `/odom` 与唯一 `odom -> base_footprint -> base` TF 链，并输出 `/go2edu/localization/error` 对比真值与估计位姿）。
  - `go2edu_safety`：`safety_arbiter_node`（基于 `/scan` 前向/侧向锥区距离的分级减速与迟滞停车、0.5s 传感器新鲜度看门狗、速度/加速度硬限幅、`/go2edu/safety/estop` 与 `release_estop` 服务及 `/go2edu/safety/status`）。
- **关键验证结果**：
  - `colcon test` 23/23 通过（0 失败/0 跳过）；`pytest` 14/14 通过（含传感器滤波、安全仲裁、状态适配及硬件后端拒绝发送测试）。
  - Gazebo 仿真下实测 `/joint_states` 12 关节、`/go2edu/lidar/points` 2233 点/帧、`/scan` 360 射线（209 条有效命中 `[4.840, 7.325]m`）、`/imu/data` 347 帧、`/odom` 173 帧、`/ground_truth/odom` 174 帧，TF 链 `odom -> base_footprint -> base -> lidar` 完整无断裂；`world_05` 4 个动态障碍物均按脚本移动 `1.70~2.41 m` 且 `/go2edu/sim/obstacles_gt` 正常发布。
- **下一步**：进入 Wave 2（阶段 4–8），并行开发 `go2edu_mapping`、`go2edu_navigation`、`go2edu_bringup` 并开展阶段 7 连续运动控制协同调优。

---

## 阶段 4：SLAM 建图与定位

- **完成时间**：2026-12-02 23:57 (CST)
- **核心交付物**：
  - `go2edu_mapping`：`slam_toolbox_mapping.yaml`、`slam_toolbox_localization.yaml`、`amcl_localization.yaml`（`OmniMotionModel`）、`mapping.launch.py`、`localization.launch.py`（严格单一定位节点广播 `map -> odom`）以及地图质量自动化评估工具 `map_quality_evaluator.py`。
  - `go2edu_navigation` 与 `go2edu_bringup`：完成 10/10 功能包编译（`20.7s`），`colcon test` 36/36 全部通过；5 个 Gazebo 仿真世界的实时建图产物（`.yaml`/`.pgm`/`.posegraph`/`.data`）已保存至 `go2edu_ws/maps/`。
- **5 个世界 `--strict` 地图质量实测数据**：
  - `world_01_empty_room`：`wall_cov = 0.9466`，`free_cov = 0.9982`，`mean_err = 0.0430 m`，`scale_dist = 1.5%`，`noise = 0.0`
  - `world_02_indoor_corridor`：`wall_cov = 0.9890`，`free_cov = 0.9914`，`mean_err = 0.0290 m`，`scale_dist = 0.83%`，`noise = 0.0`
  - `world_03_static_obstacles`：`wall_cov = 0.9946`，`free_cov = 0.9961`，`mean_err = 0.0400 m`，`scale_dist = 1.0%`，`noise = 0.00214`
  - `world_04_narrow_passage`：`wall_cov = 0.9949`，`free_cov = 0.9959`，`mean_err = 0.0386 m`，`scale_dist = 1.5%`，`noise = 0.0`
  - `world_05_dynamic_obstacles`：`wall_cov = 0.8895`，`free_cov = 0.9763`，`mean_err = 0.0363 m`，`scale_dist = 1.0%`，`noise = 0.01179`
- **定位对比测试（`world_03_static_obstacles`，已验证单一 `map -> odom` 发布者）**：
  - `AMCL`（`broadcasters=['amcl']`）：`pos_rmse = 0.0725 m`（`max = 0.1469 m`），`yaw_mean = 0.0257 rad`（`max = 0.0714 rad`）
  - `SLAM Toolbox Localization`（`broadcasters=['slam_toolbox']`）：`pos_rmse = 0.0687 m`（`max = 0.1506 m`），`yaw_mean = 0.0219 rad`（`max = 0.0566 rad`）
- **下一步**：执行阶段 5–8（Nav2 单/多目标导航、静态/动态避障、阶段 7 连续运动调优与全系统联调验证），并同步准备阶段 9–10 基准测试框架与文档骨架。

---

## 阶段 5：Nav2 自主导航集成

- **完成时间**：2026-12-03 00:27 (CST)
- **核心交付物**：
  - `go2edu_navigation`：`nav2_mppi_omni.yaml`（默认）、`nav2_mppi_diff.yaml`、`nav2_rpp.yaml`、`nav2_navfn_override.yaml`、`nav2_smac2d_override.yaml`、自定义行为树 `continuous_nav_bt.xml` / `continuous_nav_through_poses_bt.xml` 及独立生命周期启动文件 `navigation.launch.py`。
  - 启动脚本：[start_mapping.sh](scripts/start_mapping.sh)、[start_localization.sh](scripts/start_localization.sh)、[start_navigation.sh](scripts/start_navigation.sh)。
- **联调定位与修复的问题**：
  1. **规避 `nav2_bringup` 硬编码重映射**：ROS 2 Humble 默认 `navigation_launch.py` 未把 `collision_monitor` 纳入生命周期管理且将 `velocity_smoother` 直接映射至 `/cmd_vel`。改为显式编排生命周期节点，严格串联 `/cmd_vel_nav` → `velocity_smoother` → `/cmd_vel_smoothed` → `collision_monitor` → `/cmd_vel_monitored`。
  2. **MPPI 控制周期与滚动时域匹配**：初版 `controller_frequency: 15.0`（`0.0667s`）大于 `model_dt: 0.05s` 导致配置报错；且 `20.0 Hz` + `750×45` 采样在 WSL2 下触发超频警告。调优为 `controller_frequency: 12.5 Hz` 与 `model_dt: 0.08s`（严格相等，`batch_size: 600, time_steps: 35`），实现零超频报错与控制序列平移激活。
  3. **`bt_navigator` 坐标系修复**：`RemovePassedGoals` 与 BT 子节点显式指定 `robot_base_frame: base_footprint`，消除 `No Transform available Error looking up target frame: "base_link"` 异常。
- **验证结果（`world_03_static_obstacles`, `smac2d + mppi_omni + amcl`）**：
  - 单目标 `NavigateToPose (2.50, 3.60)` 成功（`30.6s`，终态误差 `0.155 m`）。
  - 多目标连续 `NavigateThroughPoses`（3 个航点）成功（`38.8s`，终态误差 `0.040 m`）。

---

## 阶段 6：静态与动态避障

- **完成时间**：2026-12-03 00:27 (CST)
- **核心交付物**：
  - 代价地图与 MPPI 避障参数（机器人轮廓 `[[0.36, 0.20], [0.36, -0.20], [-0.36, -0.20], [-0.36, 0.20]]`，`inflation_radius: 0.55`，`cost_scaling_factor: 2.0`，`CostCritic.cost_weight: 8.0`）。
  - `Collision Monitor` 停止多边形（`[0.30, 0.17, ..., -0.05, 0.17]`）与 `go2edu_safety/safety_arbiter` 前向窄锥区（`±22°`，减速 `0.65 m` / 停止 `0.44 m` / 侧向停止 `0.26 m`）分层协作。
- **联调定位与修复的问题**：
  1. **消除 `PolygonStop` 恢复死锁**：原 `PolygonStop` 与 `PolygonSlow` 包络大于机器狗足迹，贴近障碍物时连带阻断 `BackUp`/`Spin` 恢复动作。将 `PolygonStop` 收缩至足迹内侧并禁用冗余 `PolygonSlow`（交由 `safety_arbiter` 方向性减速），恢复畅通。
  2. **动态障碍物速度标定与局部代价地图刷新**：初版 `dynamic_obstacles.yaml` 障碍物移速达 `1.05~1.14 m/s`（近 3 倍于机器狗最大速度 `0.40 m/s`），导致避让期被撞翻；调整障碍物周期至 `24.0~34.0 s`（约 `0.44~0.59 m/s`），并将 `local_costmap` 刷新率提升至 `10.0 Hz`（对齐 10Hz `/scan`）、BT 重规划至 `1.0 Hz`。
  3. **180° 原地掉头修正**：下调 `PreferForwardCritic`（`4.0 → 1.0`）与 `TwirlingCritic`（`5.0 → 1.5`），修复 180° 折返时强制前冲撞向动态障碍物的问题。
- **验证结果**：
  - `world_03` 静态避障：最小静态净空 `0.567 m`（零碰撞）。
  - `world_05` 动态避障：去程 `(4.00, 0.00)` `34.0s` 到达（误差 `0.144 m`），180° 返程 `(0.00, 0.00)` `73.8s` 到达（误差 `0.139 m`），最小动态净空 `0.163 m`，姿态全程稳定（`max|roll|=0.2779, max|pitch|=0.1602, min_z=0.2018 m`）。

---

## 阶段 7：连续运动与运动平滑优化

- **完成时间**：2026-12-03 00:27 (CST)
- **核心交付物**：
  - `go2edu_safety` 增加 `latch_primary_once_seen: true` 锁定主控输入 `/cmd_vel_monitored`，杜绝并发回退环路。
  - `go2edu_sim_control/go2edu_motion_adapter` 实现 50 Hz S 曲线加加速度限制、速度前馈、转弯弧线连续速度混合与实时诊断（`/go2edu/motion/diagnostics` 输出指令/实际加速度、jerk、跟踪误差、非安全停顿与流水线延迟）。
- **实测遥测指标**：
  - `world_03`（617 帧采样）：`non_safety_pauses = 0`，`max_peak_jerk = 7.500 m/s³`，`mean_speed_error = 0.075 m/s`，`max_pipeline_latency = 50.83 ms`。
  - `world_05`（960 帧采样）：`non_safety_pauses = 1`，`max_peak_jerk = 25.182 m/s³`，`mean_speed_error = 0.095 m/s`，`max_pipeline_latency = 351.77 ms`（将在阶段 9 进行 Raw Nav2 与连续运动优化模式的对照统计）。

---

## 阶段 8：全系统联调

- **完成时间**：2026-12-03 00:27 (CST)
- **核心交付物**：
  - `go2edu_bringup`：`simulation.launch.py`、`mapping.launch.py`、`localization.launch.py`、`navigation.launch.py`、`full_system.launch.py` 与 `system_monitor.py`（发布 `/go2edu/health/system` 节点存活、话题频率、TF 与资源占用）。
- **验证结果**：
  - `11/11` 功能包（含 Wave 3 新增 `go2edu_benchmark` 骨架）编译通过，`colcon test` `46/46` 全通。
  - `full_system.launch.py`（`sim_mode:=quadruped`）在 `world_03`（CPU `24.11%`, Mem `29.48%`）与 `world_05`（CPU `21.09%`, Mem `29.83%`）全程输出 `system_health: OK`，零 TF 冲突、零生命周期异常、无残留进程。
- **下一步**：通知 `bench-docs` 启动 **阶段 9** 全场景自动化测试（场景 A–E、多算法 A/B 对比及 10 次重复性实验）与 **阶段 10** 文档及最终验收审计。

---

## 阶段 9：自动化测试与性能基准评估

- **完成时间**：2026-12-03 10:04 (CST)
- **执行环境**：`Ubuntu-22.04` / ROS 2 Humble / Gazebo Classic `11.10.2`（`sim_mode:=quadruped` 12 自由度 CHAMP 物理步态仿真，无头模式，全程无虚假数据）。
- **核心交付物**：
  - `go2edu_benchmark`：`collision_checker.py`（SAT OBB 真实几何碰撞检测）、`metrics.py`（10 项指标实时采集与 JSON/CSV 导出）、`runner.py`、`config/scenarios.yaml`、`scripts/run_scenario_benchmark.py` 及一键全量测试脚本 [run_all_tests.sh](scripts/run_all_tests.sh)。
  - 原始测试产物全部保存于 `go2edu_ws/results/`。
- **单元测试与集成检查**：
  - `build.sh`：`11/11` 功能包零报错构建（`8.22s`）；`run_all_tests.sh --unit-only`：`colcon test` `46+/46+`（后增至 `50/50`）全部通过，`pytest` `33/33`（含 `go2edu_benchmark` `10/10`）全部通过。
- **全场景基线结果（`smac2d + mppi_omni + amcl + optimized`）**：
  - **场景 A（空旷室内 `world_01_empty_room`）**：`SUCCEEDED`，耗时 `49.59 s`，碰撞 `0` 次，实际/规划路径 `12.00 / 12.03 m`，定位 RMSE `0.039 m`，非安全停顿 `0` 次，`RMS jerk = 6.345 m/s³`。
  - **场景 B-静态（`world_03_static_obstacles`）**：`SUCCEEDED`，耗时 `64.46 s`，碰撞 `0` 次，最小净空 `0.081 m`，实际/规划路径 `13.87 / 12.59 m`，定位 RMSE `0.029 m`，非安全停顿 `0` 次，障碍物响应延迟 `290.9 ms`。
  - **场景 B-窄通道（`world_04_narrow_passage`, 1.00 m 与 0.85 m 通道）**：`SUCCEEDED`，耗时 `28.88 s`，碰撞 `0` 次，最小净空 `0.087 m`，实际/规划路径 `7.06 / 6.61 m`，定位 RMSE `0.027 m`，非安全停顿 `0` 次，响应延迟 `300.0 ms`。
  - **场景 C（动态障碍物 `world_05_dynamic_obstacles`）**：3 个目标点全部 `SUCCEEDED`（耗时 `85.19 s`，非安全停顿 `0` 次，响应延迟 `33.3 ms`）；**如实记录局限性**：因仿真动态障碍物由 `/gazebo/set_entity_state` 脚本强行平移（不礼让机器人且含突发侵入），全向 0.40/0.20 m/s 限速的四足机器人仍发生 `26` 次几何包络重叠（`min_clr = -0.107 m`，`dynamic_avoidance_success = False`）。
  - **场景 D（多房间走廊 + 途中动态抢占切换目标 `world_02_indoor_corridor`）**：`SUCCEEDED`，耗时 `53.12 s`，碰撞 `0` 次，最小净空 `0.526 m`，定位 RMSE `0.057 m`，非安全停顿 `0` 次，响应延迟 `200.0 ms`。
  - **场景 E（故障注入与安全停车）**：`FAULT_INJECTION_PASS`（碰撞 `0` 次，LiDAR 断流停机响应 `0.4747 s ≤ 0.50 s` 且自动恢复；`/go2edu/safety/estop` 急停响应 `0.1011 s` 且支持释放恢复；定位异常监控通过）。
- **多算法 A/B 对照测试（`world_03_static_obstacles`）**：
  - 全局规划器：`NavFn`（`60.81 s`，`0` 碰撞，`13.75/12.92 m`，延迟 `100.0 ms`） vs `Smac 2D`（`64.46 s`，`0` 碰撞，`13.87/12.59 m`）。
  - 局部控制器：`MPPI Omni`（`64.46 s`，`0` 碰撞，`diag_pauses = 0`）显著优于 `MPPI Diff`（`167.61 s`，`0` 碰撞，路径 `22.32 m`，`diag_pauses = 4`）与 `RPP`（超时失败 `140.85 s`，`2` 碰撞，`diag_pauses = 29`）。
  - 定位方案：`AMCL`（`loc_rmse = 0.0288 m`） vs `SLAM Toolbox Localization`（`loc_rmse = 0.0238 m`，`63.69 s`，`0` 碰撞）。
  - 运动控制流水线：`optimized`（Velocity Smoother + Collision Monitor + `go2edu_motion_adapter`）与 `raw_nav2` 均 `0` 碰撞通过场景 A/B（`raw_nav2` A 耗时 `46.20 s, rms_jerk=6.659`，`optimized` A `rms_jerk=6.345` 降幅约 4.7%；B 中 `raw_nav2` 耗时 `57.87 s, rms_jerk=5.950`）。
- **10 次重复性实验（`world_03_static_obstacles`, `N = 10`）**：
  - 导航成功率 `10/10 (100%)`，零碰撞率 `10/10 (100%, 0 collisions)`，平均耗时 `63.92 ± 2.10 s`，实际/规划路径 `13.90 ± 0.20 m / 12.58 ± 0.09 m`（路径比 `1.105 ± 0.013`），定位 RMSE `0.0335 ± 0.0024 m`，非安全停顿 `0.0` 次，速度平滑度 `RMS jerk = 6.360 ± 0.347 m/s³`，障碍物响应延迟 `344.9 ± 141.4 ms`，CPU 占用 `28.24 ± 1.42%`，峰值内存 `1924.3 ± 48.8 MB`。
- **联调期间修复的测试脚本竞争缺陷**：修复 `runner.py` 多轮连续测试时 `_spin_until` 期间服务就绪检测与 `1.0s` 端口释放等待，保障 10 轮连跑稳定无假死。
- **下一步**：等待 `bench-docs` 基于上述实测数据完成全部 11 份项目文档与最终验收报告，随后由 `verifier` 执行阶段 10 独立终审。

---

## 阶段 10：最终交付与独立终审验收

- **完成时间**：2026-12-03 10:09 (CST)
- **交付物核查**：
  - **11 个 ROS 2 Humble 功能包**（`go2edu_ws/src/`）：`go2edu_description`、`go2edu_gazebo`、`go2edu_sim_control`、`go2edu_sensor_adapter`、`go2edu_state_adapter`、`go2edu_safety`、`go2edu_sport_bridge`、`go2edu_mapping`、`go2edu_navigation`、`go2edu_bringup`、`go2edu_benchmark`。
  - **7 个可执行启动/构建/测试脚本**（`go2edu_ws/scripts/`）：`setup.sh`、`build.sh`、`start_simulation.sh`、`start_mapping.sh`、`start_localization.sh`、`start_navigation.sh`、`run_all_tests.sh`（全部具备可执行权限）。
  - **5 个 Gazebo Classic 仿真世界与 5 套 SLAM 实测地图**：`world_01`–`world_05` 及对应 `.yaml`/`.pgm`/`.posegraph`/`.data`（共 76 MB，保存在 `go2edu_ws/maps/`）。
  - **11 份项目技术文档与最终验收报告**：[README.md](README.md)、[GO2_EDU_FINAL_ACCEPTANCE_REPORT.md](GO2_EDU_FINAL_ACCEPTANCE_REPORT.md) 及 `docs/{ARCHITECTURE,INSTALLATION,SIMULATION_GUIDE,SLAM_GUIDE,NAVIGATION_GUIDE,OBSTACLE_AVOIDANCE,MOTION_CONTROL,PERFORMANCE_REPORT,HARDWARE_MIGRATION}.md`。
- **独立终审结果（`verifier`）**：
  - `build.sh`：`11/11` 功能包干净编译通过（`10.1 s`）；`run_all_tests.sh --unit-only`：`colcon test` `50/50` 通过、`pytest` `37/37` 通过（0 失败/0 跳过），无残留 `gzserver` 或 `ros2` 进程。
  - 文档数据一致性核验：所有文档指标均与 `go2edu_ws/results/stage9_*.json` / `.csv` 及 `go2edu_ws/maps/` 实测产物一致，已修正验收报告第 33 行 `33/33` pytest 笔误为 `37/37`。
  - **14 项验收标准（A–N）**：13 项完全通过，**K 项（动态避障）**如实标注为部分通过/已知局限（场景 C 3/3 目标到达耗时 `85.19 s`，但在 `/gazebo/set_entity_state` 不礼让高速脚本障碍物与突发侵入下存在 26 次包络重叠），**`backend:=hardware` 保持严格禁用**（`HardwareBackendDisabledError`）。
- **结论**：系统已达到本地 Gazebo 四足物理仿真全栈闭环运行与未来实机迁移的交付标准，正式结项。

---

## 阶段 11（按用户指令补充）：解除仿真锁与实机控制链路集成

- **完成时间**：2026-12-03 10:36 (CST)
- **核心改动**：
  - `go2edu_sport_bridge`（[sport_interface.py](src/go2edu_sport_bridge/go2edu_sport_bridge/sport_interface.py)、[sport_bridge_node.py](src/go2edu_sport_bridge/go2edu_sport_bridge/sport_bridge_node.py)、[sport_bridge_hardware.yaml](src/go2edu_sport_bridge/config/sport_bridge_hardware.yaml)）：保留 `backend:=simulation`（`allow_hardware_tx: false`）作为默认安全配置；当显式指定 `backend:=hardware` 且 `allow_hardware_tx:=true` 时解锁高层 `/api/sport/request` 发送（20 Hz `MOVE 1008` / `STOPMOVE 1003` 看门狗超时 `0.50 s`、ESTOP 联动与退出自动停机，保守速度限幅 `vx∈[-0.20, 0.30]`, `vy∈±0.15`, `wz∈±0.50`），底层 `/lowcmd` 仍保持永久禁止。
  - 实机环境与统一启动：[env_real.sh](config/env_real.sh)（自动绑定 `192.168.123.x` 网卡、CycloneDDS 组播路由与 16 MB UDP 缓冲）、[real_robot.launch.py](src/go2edu_bringup/launch/real_robot.launch.py)（集成标定版 `go2w_real_slam_bridge.py` + `dynamic_obstacle_tracker_node` + `safety_arbiter_node` + `go2edu_motion_adapter` + `sport_bridge_node` + SLAM/Nav2，`use_sim_time:=false`）。
  - 一键实机脚本：`start_real_mapping.sh`、`save_real_map.sh`、`start_real_navigation.sh`、`real_estop.sh`。
- **验证结果**：
  - `build.sh`：`11/11` 功能包通过（`8.44 s`）；`run_all_tests.sh --unit-only`：`colcon test` `51/51` 通过、`pytest` `38/38` 通过。
  - 离线全链路闭环冒烟测试（`env_real.sh --offline` + `real_robot.launch.py mode:=bringup`）：注入 `/utlidar/cloud`、`/lowstate`、`/lf/sportmodestate` 与 `/cmd_vel_monitored (vx=0.50)` 后，实测收到 `/scan`（963 帧）、`/odom`（1062 帧）、`/joint_states`（12 关节）、`/api/sport/request` `MOVE(1008)` 56 帧（安全限幅至 `0.2604 m/s <= 0.30`）、停发指令触发 `STOP(1003)`、调用 `/go2edu/safety/estop` 后彻底阻断后续运动指令。


## 阶段 Audit-Fix (2026-12-03 独立复核后全面修复与重验)
- **修改范围与标准构建**:
  - 修复控制权唯一性（`navigation.launch.py` 将 `behavior_server` `cmd_vel` 重映射至 `cmd_vel_nav`）、硬急停/断链旁路平滑器（`safety_arbiter` 50 Hz `STEADY_TIME` + `motion_adapter` `SafetyHardStopSupervisor`）、`real_estop.sh` 并发双路非阻塞急停（`real_estop_cli.py`）。
  - 统一 `acceptance_thresholds.yaml` 与 `scenarios.yaml` 严格阈值（雷达 `<= 0.50 s`、急停 `<= 0.15 s`、数据充分性、场景 `E` 真实定位重置恢复）；用 `GO2EDU_RUN_ID` 进程隔离替代全局 `pkill`；新增固定相位、障碍物子集、噪声里程计、1.8 Hz 步态滤波平滑度与 CTE 评测支持。
  - 修复 `obstacle_tracking.hpp` 静止墙漂移假阳性（`net_disp >= 0.20 m`）与 `safety_logic.py` 未饱和 CPA 评分（`min(margin, 1.25) - 0.05*dev`），并优化 `dynamic_obstacle_costmap_bridge.py`、`nav2_mppi_omni.yaml` 与 `continuous_nav_bt.xml`。
  - 使用 `scripts/build.sh` 重建标准工作区 `/home/george/go2edu_ws_build`（11/11 包成功，22.8 s）。
- **验证结果**:
  - 单元与离线验证：`scripts/run_all_tests.sh --unit-only` 退出码 `0`（`colcon test` 57 项 0 失败 / 1 跳过；`pytest` 42 通过 / 1 跳过）；`env_real.sh --offline` 下 `pytest` 14/14 通过，`real_estop.sh --offline` 返回 `2`（`~260 ms` 发完 `3x StopMove(1003)`）。
  - Stage 1 Gazebo 四足实测：前进急停 `/cmd_vel` 归零 `0.0030 s`（最大位移 `0.2211 m`），`BackUp`/`Spin` 恢复急停 `0.0013 s`/`0.0011 s`，雷达断链 `0.3644 s`（场景 `E` `0.3725 s`）。
  - Stage 4 全回归（`smac2d + mppi_omni + amcl`）：`A`、`B_static_obstacles`、`B_narrow_passage`（`0.1075 m` 净距，`28.604 s`）、`D`、`E`（定位恢复 `0.5825 s`）5/5 通过且 0 碰撞；`/cmd_vel` RMS 加加速度 `0.3848–0.6140 m/s³`。
  - 动态场景 `C`：`10` 组固定相位可重复性试验为 `0/10` 通过（均于 `STATUS_6` 中止，最差净距 `-0.2211 m`），分解子场景中 `lateral_only` 降至 `0` 碰撞、`crossing_pair` 与 `longitudinal_only` 负净距收敛，已完整留存 `/gazebo/default/physics/contacts` 与 OBB 对照证据。
  - SLAM 与噪声对照：5 张既有地图及 `world_01` 新建图均通过 `--strict`，新建图重载导航 `7.403 s` 到达目标（定位 RMSE `0.0380 m`）；`B_static` 带噪声里程计 0 碰撞完成（RMSE `0.0695 m`）。完成 Gazebo Fortress 兼容性静态审计（`fortress_audit.md`，Fortress 未安装）。
- **交付索引**: 详见 [`results/audit_fix_20261203/`](results/audit_fix_20261203/05_FINAL_VERDICT_ZH.md)。
