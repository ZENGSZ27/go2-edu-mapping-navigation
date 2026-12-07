# Continuous Motion Control Guide (`go2edu_sim_control`)

---

## 1. CHAMP Quadruped Configuration

Configured in [gait.yaml](src/go2edu_sim_control/config/gait/gait.yaml):
- `knee_orientation: ">>"`, `com_x_translation: 0.021` (aligned to URDF `base` COM `x=0.021112`), `nominal_height: 0.225 m`, `swing_height: 0.05 m`, `stance_depth: 0.01 m`, `stance_duration: 0.25 s`, `odom_scaler: 0.9`.

---

## 2. `go2edu_motion_adapter` (50 Hz C++ S-Curve & Continuous Blending)

Configured in [motion_adapter.yaml](src/go2edu_sim_control/config/motion_adapter.yaml) and [go2edu_motion_adapter_node.cpp](src/go2edu_sim_control/src/go2edu_motion_adapter_node.cpp):
- **Elliptic Velocity Coupling**: `vx∈[-0.25, 0.42]`, `vy_max=0.20`, `wz_max=0.75`, `rot_coupling_weight=0.35`.
- **Turn-Arc Blending**: `turn_arc_min_linear_ratio=0.35`, `turn_arc_gain=1.2`, `turn_arc_floor_vx=0.05` (maintains smooth forward arc motion rather than stop-and-spin).
- **Jerk-Limited S-Curve**: `max_accel=[1.10, 0.80, 1.80]`, `max_decel=[1.60, 1.20, 2.40]`, `max_jerk=[6.00, 4.50, 10.00]`, `accel_gain=9.0`, `feedforward_gain=0.75`.
- **Diagnostics (`/go2edu/motion/diagnostics`, 10 Hz)**: reports `non_safety_pause_count`, `total_pause_sec`, `pipeline_latency_ms`, `actual_accel`, `actual_jerk`, and `tracking_error`.

---

## 3. Verified Stage 7 & Stage 9 Motion Smoothness Results

### Pipeline A/B Comparison (`optimized` vs `raw_nav2`, `smac2d + mppi_omni + amcl`)

| Scenario | Pipeline | Time (s) | Non-Safety Pauses (GT / Diag) | Mean Speed (m/s) | Max Accel (m/s²) | RMS Jerk (m/s³) | Angular RMS Jerk (rad/s³) | Pipeline Latency (ms) |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **A (`world_01`)** | `optimized` | `49.59` | `0 / 0` | `0.2453` | `4.3518` | `6.3447` | **`17.89`** | `25.76` |
| **A (`world_01`)** | `raw_nav2` | `46.20` | `0 / 0` | `0.2393` | `0.8513` | `6.6593` | `65.32` | `25.39` |
| **B (`world_03`)** | `optimized` (`10`-trial mean) | `63.92 ± 2.10` | `0 / 0.3` | `0.2222` | `2.5029` | `6.3602 ± 0.35` | `48.06` | `26.98` |
| **B (`world_03`)** | `raw_nav2` | `57.87` | `0 / 0` | `0.2213` | `0.9699` | `5.9500` | `52.19` | `26.32` |

### Observations from Real Telemetry

1. **Zero Stop-and-Turn Pauses**: Across all baseline Scenarios A, B (`static_obstacles` & `narrow_passage`), C, D (mid-run preemption), and E (`optimized` + `mppi_omni`), trajectory-level `non_safety_pause_count` was **`0`**, and `go2edu_motion_adapter` diagnostic pauses were **`0`** in 8/10 repeatability trials (mean `0.3` pauses / `0.21 s` across 10 trials).
2. **Angular Jerk Reduction in Multi-Goal Turning**: In Scenario A (`NavigateThroughPoses` across 4 corners), `optimized` reduced `/ground_truth/odom` angular RMS jerk by **`72.6%`** (`17.89` vs `65.32 rad/s³`) and linear RMS jerk by `4.7%` (`6.34` vs `6.66 m/s³`) compared to `raw_nav2`.
3. **Quadruped Gait Vibration Floor**: Because `rms_jerk_mps3` is differentiated from `/ground_truth/odom` on `base` at 50 Hz, physical CHAMP footstep impacts (~4 Hz gait cycle) create an inherent `~5.8–6.8 m/s³` vibration floor regardless of command smoothing, while command-chain pipeline latency stays bounded at `25–31 ms`.
