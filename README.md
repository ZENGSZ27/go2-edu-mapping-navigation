# Unitree Go2 EDU 自主建图与导航系统

面向 **Unitree Go2 EDU** 12 自由度四足机器人的模块化 ROS 2 Humble 工作空间，覆盖 Gazebo 仿真、SLAM 建图、Nav2 导航、动态障碍物规避、连续运动控制、安全仲裁与自动化基准测试。机器人模型与步态由 **CHAMP** 驱动，仿真环境为 **Gazebo Classic 11**，整体运行于 WSL2（`Ubuntu-22.04`）。

> **安全默认与实机解锁**：系统默认使用 `backend:=simulation`（`allow_hardware_tx:=false`），不会向实机下发任何指令。实机部署脚本（`start_real_mapping.sh`、`start_real_navigation.sh`）必须显式指定 `backend:=hardware allow_hardware_tx:=true`，并采用保守速度限幅（`vx<=0.30 m/s`）、`0.50 s` 的 `StopMove` 看门狗，同时永久禁止底层 `/lowcmd` 通道。

---

## 一、仓库概览

| 功能包 | 作用 | 关键节点 / 入口 |
| :--- | :--- | :--- |
| `go2edu_description` | 自包含的 12 自由度 Go2 EDU xacro/URDF、网格模型、`ros2_control`（200 Hz 力矩控制）、L1 激光雷达、IMU 与 p3d 真值 | `go2_edu.urdf.xacro`、`display.launch.py` |
| `go2edu_gazebo` | 5 个确定性 Gazebo Classic 世界（`world_01`–`world_05`）、动态障碍物脚本管理器、世界碰撞边界 | `gazebo.launch.py`、`dynamic_obstacle_manager.py` |
| `go2edu_sim_control` | CHAMP 四足步态 / 关节 / 连杆配置，以及 50 Hz C++ S 曲线平滑运动适配 | `champ_controller.launch.py`、`go2edu_motion_adapter_node` |
| `go2edu_sensor_adapter` | C++ 将 PointCloud2 投影为 360 线 `/scan`（机体盒 + 高度 + 离群点过滤），并跟踪移动点簇 | `lidar_processor_node`、`dynamic_obstacle_tracker_node` |
| `go2edu_state_adapter` | 统一发布 `odom -> base_footprint -> base` TF 与 `/odom`，可选噪声 / 漂移模型与定位误差统计 | `state_adapter_node` |
| `go2edu_safety` | 50 Hz 分方向滞回减速 / 急停、0.5 s 传感器新鲜度看门狗、加速度限幅与 E-stop 服务 | `safety_arbiter_node` |
| `go2edu_sport_bridge` | 仿真速度路由（`/cmd_vel_safe` → `/go2edu/cmd_vel_backend`），以及默认关闭的 Unitree SDK2 实机通道骨架 | `sport_bridge_node` |
| `go2edu_mapping` | SLAM Toolbox 异步建图、AMCL / SLAM Toolbox 定位（唯一 `map->odom`）、严格地图质量评估 | `mapping.launch.py`、`localization.launch.py`、`map_quality_evaluator.py` |
| `go2edu_navigation` | Nav2 配置（`smac2d`/`navfn` × `mppi_omni`/`mppi_diff`/`rpp`）、连续运动行为树、速度平滑器与碰撞监控 | `navigation.launch.py`、`continuous_nav_bt.xml` |
| `go2edu_bringup` | 统一启动入口（`sim`、`mapping`、`localization`、`navigation`）与实时 `/go2edu/health/system` 健康监控 | `full_system.launch.py`、`system_monitor.py` |
| `go2edu_benchmark` | 无界面 Gazebo 基准测试（场景 A–E、10 次重复性、A/B 对比）、OBB 碰撞检测与指标套件 | `run_scenario_benchmark.py`、`scenarios.yaml` |

**技术栈**：ROS 2 Humble · Gazebo Classic 11 · CHAMP · Nav2（Smac Planner / MPPI / RPP）· SLAM Toolbox · AMCL · Unitree SDK2（实机通道默认关闭）

---

## 二、目录结构

```text
go2edu_ws/                         # 仓库根目录
├── src/                           # 11 个 ROS 2 功能包
├── maps/                          # 5 套仿真建图结果（.yaml / .pgm / .data / .posegraph）
├── scripts/                       # 环境检查、编译、启动、测试与实机脚本
├── config/                        # 仿真 / 实机环境配置（env.sh、env_real.sh）
├── docs/                          # 9 份技术文档
├── logs/                          # 开发阶段日志（STAGE_LOG.md）
├── README.md
└── GO2_EDU_FINAL_ACCEPTANCE_REPORT.md
```

> `build/`、`install/`、`log/`、`results/` 等编译与运行产物已通过 `.gitignore` 排除；编译后会在原生 ext4 的 `~/go2edu_ws_build/{build,install}` 下生成。

---

## 三、快速开始（WSL2 Ubuntu-22.04）

```bash
# 克隆仓库
git clone https://github.com/ZENGSZ27/go2-edu-mapping-navigation.git
cd go2-edu-mapping-navigation
```

所有 ROS 2 与 Gazebo 命令均在 `Ubuntu-22.04`（WSL2）中执行；编译产物放在原生 ext4 的 `~/go2edu_ws_build/{build,install}`，以避开 NTFS 9P 挂载在编译速度与软链接安装（`--symlink-install`）上的限制。

```bash
# 1. 检查依赖与目录结构
bash scripts/setup.sh

# 2. 编译全部功能包（--symlink-install）
bash scripts/build.sh

# 3. 启动无界面 Gazebo 仿真（默认四足模式）
bash scripts/start_simulation.sh --headless --world world_01_empty_room

# 4. 在仿真中启动 SLAM Toolbox 建图
bash scripts/start_mapping.sh --with-sim --headless --world world_02_indoor_corridor

# 5. 使用已保存地图启动 AMCL 定位
bash scripts/start_localization.sh --with-sim --headless --mode amcl \
  --world world_03_static_obstacles --map maps/world_03_static_obstacles.yaml

# 6. 启动完整 Nav2 导航栈（默认：smac2d + mppi_omni + amcl）
bash scripts/start_navigation.sh --with-sim --headless \
  --world world_03_static_obstacles --map maps/world_03_static_obstacles.yaml

# 7. 运行单元测试（colcon test + pytest）或全量自动化基准测试
bash scripts/run_all_tests.sh --unit-only
bash scripts/run_all_tests.sh --scenarios A,B,C,D,E --trials 1

# 8. 实机 Go2 EDU（以太网 192.168.123.x、CycloneDDS、use_sim_time:=false）
bash scripts/start_real_mapping.sh
bash scripts/save_real_map.sh go2_real_room
bash scripts/start_real_navigation.sh maps/go2_real_room.yaml
bash scripts/real_estop.sh
```

---

## 四、文档导航

- [ARCHITECTURE.md](docs/ARCHITECTURE.md)：系统架构、速度链路、TF 树、话题与安全隔离
- [INSTALLATION.md](docs/INSTALLATION.md)：WSL2 Ubuntu-22.04 环境、overlay 编译布局与常见问题
- [SIMULATION_GUIDE.md](docs/SIMULATION_GUIDE.md)：Go2 EDU 的 URDF/CHAMP 模型、5 个 Gazebo 世界与动态障碍物管理器
- [SLAM_GUIDE.md](docs/SLAM_GUIDE.md)：SLAM Toolbox 建图、AMCL 与 SLAM Toolbox 定位对比、地图质量指标
- [NAVIGATION_GUIDE.md](docs/NAVIGATION_GUIDE.md)：Nav2 规划器（`smac2d`/`navfn`）、控制器（`mppi_omni`/`mppi_diff`/`rpp`）与连续运动行为树
- [OBSTACLE_AVOIDANCE.md](docs/OBSTACLE_AVOIDANCE.md)：静态 / 窄通道与动态障碍物感知、跟踪与碰撞监控
- [MOTION_CONTROL.md](docs/MOTION_CONTROL.md)：CHAMP 步态控制、S 曲线冲击限制、转弯圆弧混合与诊断
- [PERFORMANCE_REPORT.md](docs/PERFORMANCE_REPORT.md)：场景 A–E 的 10 次重复与 A/B 定量基准指标
- [HARDWARE_MIGRATION.md](docs/HARDWARE_MIGRATION.md)：Unitree SDK2 / Go2 EDU 实机部署的仿真到实机接口映射
- [GO2_EDU_FINAL_ACCEPTANCE_REPORT.md](GO2_EDU_FINAL_ACCEPTANCE_REPORT.md)：依据验收准则 A–N 的最终验收评估
