# Performance & Benchmark Report (`go2edu_benchmark`)

All results below were recorded directly from headless Gazebo Classic 11 (`sim_mode:=quadruped`) runs on the frozen `go2edu_ws` codebase using [run_scenario_benchmark.py](src/go2edu_benchmark/scripts/run_scenario_benchmark.py). Raw JSON and CSV artifacts reside in `go2edu_ws/results/`.

---

## 1. Unit & Integration Verification

- **Build (`build.sh`)**: `11/11` packages compiled cleanly (`8.51 s` clean build on ext4 `~/go2edu_ws_build`).
- **Unit Suites (`colcon test` + `pytest`)**: `50/50` `colcon test` assertions passed (`0` errors, `0` failures, `0` skipped); `pytest` `37/37` passed (`10/10` in `test_metrics_and_collision.py`).

---

## 2. Baseline Scenario Suite A–E (`smac2d + mppi_omni + amcl + optimized`)

| Scenario | World | Status | Time (s) | GT Collisions | Min Clr (m) | Plan / Actual (m) | Loc RMSE (m) | Pauses (GT/Diag) | Mean Spd (m/s) | RMS Jerk (m/s³) | Obs→Cmd Lat (ms) | CPU % | Max RSS (MB) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **A** | `world_01` | `SUCCEEDED` | `49.59` | `0` | `2.146` | `12.03 / 12.00` (`0.998×`) | `0.0390` | `0 / 0` | `0.245` | `6.345` | — | `29.69` | `1845.8` |
| **B_static** | `world_03` | `SUCCEEDED` | `64.46` | `0` | `0.081` | `12.59 / 13.87` (`1.102×`) | `0.0288` | `0 / 0` | `0.226` | `6.540` | `290.9` | `40.21` | `1860.9` |
| **B_narrow** | `world_04` | `SUCCEEDED` | `28.88` | `0` | `0.087` | `6.61 / 7.06` (`1.069×`) | `0.0268` | `0 / 0` | `0.247` | `6.806` | `300.0` | `29.44` | `1803.6` |
| **C** | `world_05` | `SUCCEEDED`* | `85.19` | `26` | `-0.107` | `12.74 / 18.27` (`1.435×`) | `0.0432` | `0 / 0` | `0.218` | `6.441` | `33.3` | `30.35` | `1908.4` |
| **D** | `world_02` | `SUCCEEDED` | `53.12` | `0` | `0.526` | `15.12 / 13.05` (`0.863×`) | `0.0569` | `0 / 0` | `0.248` | `5.767` | `200.0` | `28.26` | `1837.6` |
| **E** | `world_01` | `FAULT_PASS` | `4.89` | `0` | `4.365` | `3.00 / 0.87` (`0.290×`) | `2.3591`† | `0 / 0` | `0.183` | `8.092` | — | `33.44` | `1888.9` |

\* Scenario C completed all 3 goals (`C1`, `C2`, `C3`) without timeout, but recorded `dynamic_avoidance_success = False` (`26` OBB overlaps against non-yielding `SetEntityState` obstacles + mid-run `1.35 m` sudden intrusion teleport).  
† Scenario E `loc_rmse` reflects the intentionally injected `(+3.5 m, +2.5 m)` `/initialpose` localization anomaly before recovery. Fault timings: LiDAR timeout safe stop `0.4747 s` (`<= 0.50 s`), E-stop `0.1011 s`, `0` collisions.

Source files: [stage9_base_acde_*014419.json](results/stage9_base_acde_smac2d_mppi_omni_amcl_optimized_20261203_014419.json), [stage9_base_b_static_*093527.json](results/stage9_base_b_static_smac2d_mppi_omni_amcl_optimized_20261203_093527.json), [stage9_base_b_narrow_*093612.json](results/stage9_base_b_narrow_smac2d_mppi_omni_amcl_optimized_20261203_093612.json).

---

## 3. A/B Comparisons (`world_03_static_obstacles` & `world_01_empty_room`)

| Axis | Configuration | Result | Time (s) | Collisions | Plan / Actual (m) | Loc RMSE (m) | Diag Pauses | RMS Jerk (m/s³) | Ang Jerk (rad/s³) | Obs Lat (ms) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Planner** | `smac2d` + `mppi_omni` | `SUCCEEDED` | `64.46` | `0` | `12.59 / 13.87` | `0.0288` | `0` | `6.540` | `19.59` | `290.9` |
| **Planner** | `navfn` + `mppi_omni` | `SUCCEEDED` | `60.81` | `0` | `12.92 / 13.75` | `0.0324` | `0` | `6.286` | `60.04` | `100.0` |
| **Controller** | `mppi_omni` | `SUCCEEDED` | `64.46` | `0` | `12.59 / 13.87` | `0.0288` | `0` | `6.540` | `19.59` | `290.9` |
| **Controller** | `mppi_diff` | `SUCCEEDED` | `167.61` | `0` | `12.10 / 22.32` | `0.0274` | `4` (`3.54 s`) | `5.397` | `17.92` | `100.0` |
| **Controller** | `rpp` | `GOAL_TIMEOUT` | `140.85` | `2` | `8.22 / 18.85` | `0.0276` | `29` (`20.36 s`) | `6.552` | `49.51` | `33.3` |
| **Localization** | `amcl` | `SUCCEEDED` | `64.46` | `0` | `12.59 / 13.87` | `0.0288` | `0` | `6.540` | `19.59` | `290.9` |
| **Localization** | `slam_toolbox` | `SUCCEEDED` | `63.69` | `0` | `12.34 / 13.62` | `0.0238` | `0` | `5.958` | `63.35` | `275.0` |
| **Pipeline (A)** | `optimized` (`world_01`) | `SUCCEEDED` | `49.59` | `0` | `12.03 / 12.00` | `0.0390` | `0` | `6.345` | **`17.89`** | — |
| **Pipeline (A)** | `raw_nav2` (`world_01`) | `SUCCEEDED` | `46.20` | `0` | `11.28 / 10.94` | `0.0395` | `0` | `6.659` | `65.32` | — |
| **Pipeline (B)** | `raw_nav2` (`world_03`) | `SUCCEEDED` | `57.87` | `0` | `11.61 / 12.58` | `0.0292` | `0` | `5.950` | `52.19` | `180.0` |

Source files: `stage9_ab_navfn_*.json`, `stage9_ab_mppidiff_*.json`, `stage9_ab_rpp_*.json`, `stage9_ab_slamloc_*.json`, `stage9_ab_rawnav2_a_*.json`, `stage9_ab_rawnav2_b_*.json` in `go2edu_ws/results/`.

---

## 4. 10-Trial Repeatability (`B_static_obstacles`, `world_03`, `sim_mode:=quadruped`)

Dataset: [stage9_repeat10_b_static_*100343.json](results/stage9_repeat10_b_static_smac2d_mppi_omni_amcl_optimized_20261203_100343.json) (and `.csv`).

| Metric (10 Trials) | Mean ± Std | Min | Max |
| :--- | :---: | :---: | :---: |
| Navigation Success Rate | **`1.0000` (10/10)** | `1.0` | `1.0` |
| Ground-Truth Collision Count (total / rate) | **`0` (`1.0000` collision-free)** | `0` | `0` |
| Minimum Obstacle Clearance (m) | `0.0662 ± 0.0221` | `0.0338` | `0.1003` |
| Elapsed Time (s) | `63.9214 ± 2.1044` | `61.2470` | `68.5300` |
| Planned Path Length (m) | `12.5823 ± 0.0918` | `12.3444` | `12.6567` |
| Actual Path Length (m) | `13.8976 ± 0.1968` | `13.4989` | `14.1779` |
| Path Efficiency Ratio (`actual / planned`) | `1.1045 ± 0.0126` | `1.0767` | `1.1284` |
| Localization Position RMSE vs GT (m) | `0.0335 ± 0.0024` | `0.0288` | `0.0361` |
| Localization Yaw RMSE vs GT (rad) | `0.0269 ± 0.0010` | `0.0250` | `0.0280` |
| Non-Safety Pause Count (Trajectory / Diag) | `0.0000` / `0.3000 ± 0.6403` | `0` / `0` | `0` / `2` |
| Non-Safety Pause Duration (Trajectory / Diag, s) | `0.0000` / `0.2104 ± 0.4226` | `0.0` / `0.0` | `0.0` / `1.14` |
| Linear Speed Mean / Max (m/s) | `0.2222 ± 0.0047` / `0.6165 ± 0.0620` | `0.2119` | `0.7597` |
| Linear Accel Mean / Max (m/s²) | `0.3487 ± 0.0181` / `2.5029 ± 1.0255` | `0.3182` | `4.0706` |
| Linear RMS Jerk (m/s³) | `6.3602 ± 0.3472` | `5.8742` | `7.2140` |
| Angular RMS Jerk (rad/s³) | `48.0574 ± 18.4384` | `17.7059` | `61.6853` |
| Obstacle-to-Cmd Response Latency (ms) | `344.9170 ± 141.3726` | `100.00` | `616.67` |
| Motion Adapter Pipeline Latency (ms) | `26.9830 ± 2.3637` | `25.54` | `33.66` |
| System CPU Utilization Mean / Max (%) | `28.2440 ± 1.4193` / `58.7300 ± 14.1355` | `25.65` | `71.95` |
| Process Tree Max RSS Memory (MB) | `1924.3310 ± 48.7992` | `1843.68` | `1978.99` |
