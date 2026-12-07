# Navigation Guide (`go2edu_navigation`)

---

## 1. Launch Arguments & Supported Combinations

[navigation.launch.py](src/go2edu_navigation/launch/navigation.launch.py) supports:
- `planner:=smac2d|navfn` (default: `smac2d`)
- `controller:=mppi_omni|mppi_diff|rpp` (default: `mppi_omni`)
- `localization_mode:=amcl|slam_toolbox` (default: `amcl`)
- `bt_xml:=<path>` (defaults to `continuous_nav_bt.xml` & `continuous_nav_through_poses_bt.xml`)

```bash
bash scripts/start_navigation.sh --with-sim --headless \
  --world world_03_static_obstacles --map maps/world_03_static_obstacles.yaml \
  --planner smac2d --controller mppi_omni --localization-mode amcl
```

---

## 2. Planners & Controllers

- **Planners**:
  - `smac2d` ([nav2_smac2d_override.yaml](src/go2edu_navigation/config/nav2_smac2d_override.yaml)): `SmacPlanner2D`, `tolerance: 0.55`, `cost_travel_multiplier: 3.5`, smoother enabled (`w_smooth: 0.3`, `w_data: 0.2`).
  - `navfn` ([nav2_navfn_override.yaml](src/go2edu_navigation/config/nav2_navfn_override.yaml)): `NavfnPlanner` (`use_astar: true`, `tolerance: 0.55`).
- **Controllers**:
  - `mppi_omni` ([nav2_mppi_omni.yaml](src/go2edu_navigation/config/nav2_mppi_omni.yaml)): `MPPIController` (`Omni`), `vx∈[-0.20, 0.40]`, `vy_max=0.18`, `wz_max=0.70`, `batch_size=700`, `time_steps=35`, `model_dt=0.08`, `12.5 Hz`, `CostCritic.cost_weight=5.5`, `PathAlignCritic.cost_weight=6.0`, `PreferForwardCritic.cost_weight=1.5`, `TwirlingCritic.cost_weight=1.5`.
  - `mppi_diff` ([nav2_mppi_diff.yaml](src/go2edu_navigation/config/nav2_mppi_diff.yaml)): `DiffDrive` MPPI baseline (`vy_max=0.0`).
  - `rpp` ([nav2_rpp.yaml](src/go2edu_navigation/config/nav2_rpp.yaml)): `RegulatedPurePursuitController` (`desired_linear_vel=0.34`, `lookahead_dist=0.60`).

---

## 3. Continuous Navigation Behavior Trees

- [continuous_nav_bt.xml](src/go2edu_navigation/behavior_trees/continuous_nav_bt.xml): throttles replanning with `RateController(1.0 Hz)` + `PathExpiringTimer(1.0s) + GlobalUpdatedGoal + IsPathValid`, paired with `BackUp(0.22m, 0.20m/s)` and `Spin(0.55 rad)` recovery.
- [continuous_nav_through_poses_bt.xml](src/go2edu_navigation/behavior_trees/continuous_nav_through_poses_bt.xml): uses `RateController(0.6 Hz)` and `RemovePassedGoals(radius=0.50, robot_base_frame="base_footprint")` for uninterrupted multi-waypoint traversal.

---

## 4. Verified Stage 5–9 Navigation Results (`sim_mode:=quadruped`)

### Core Scenarios (Default: `smac2d + mppi_omni + amcl + optimized`)

| Scenario | World / Task | Result | Time (s) | Collisions | Planned / Actual (m) | Loc RMSE (m) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| **A** | `world_01_empty_room` (`NavigateThroughPoses`, 4 goals) | PASS | `49.59` | `0` | `12.03 / 12.00` (`0.998`) | `0.0390` |
| **B (Static)** | `world_03_static_obstacles` (4-goal slalom) | PASS | `64.46` | `0` | `12.59 / 13.87` (`1.102`) | `0.0288` |
| **B (Narrow)** | `world_04_narrow_passage` (`1.00m` & `0.85m` gates) | PASS | `28.88` | `0` | `6.61 / 7.06` (`1.069`) | `0.0268` |
| **D** | `world_02_indoor_corridor` (mid-run goal preemption) | PASS | `53.12` | `0` | `15.12 / 13.05` (`0.863`) | `0.0569` |

### Planner & Controller A/B Comparison (`world_03_static_obstacles`)

| Variant | Result | Time (s) | Collisions | Min Clearance (m) | Actual Path (m) | Diag Pauses |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `smac2d` + `mppi_omni` *(baseline)* | PASS | `64.46` | `0` | `0.081` | `13.87` (`1.102×`) | `0` |
| `navfn` + `mppi_omni` | PASS | `60.81` | `0` | `0.077` | `13.75` (`1.064×`) | `0` |
| `smac2d` + `mppi_diff` | PASS | `167.61` | `0` | `0.161` | `22.32` (`1.845×`) | `4` (`3.54 s`) |
| `smac2d` + `rpp` | FAIL (`GOAL_TIMEOUT`) | `140.85` | `2` | `-0.131` | `18.85` (`2.294×`) | `29` (`20.36 s`) |

**Key Takeaway**: Holonomic `mppi_omni` utilizes the Go2 EDU's lateral velocity (`vy_max = 0.18 m/s`) to complete the static slalom `2.6×` faster than `mppi_diff` with zero pauses and zero collisions, whereas `rpp` (non-holonomic pure pursuit without trajectory sampling) stalls and clips obstacles (`2` collisions, `29` pauses).
