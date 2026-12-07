# Installation & Workspace Setup Guide

## 1. Supported Environment

- **Host**: Windows 11 with WSL2
- **Target Distro**: `Ubuntu-22.04` (`ROS 2 Humble Hawksbill`)
- **Simulation Engine**: Gazebo Classic `11.10.2`
- **Pre-installed Overlays**:
  - `/opt/ros/humble`
  - `~/unitree_go2w_ws/go2w_gazebo_ws/install` (provides `champ`, `champ_base`, `champ_bringup`, `champ_gazebo`, `champ_msgs`)

> **Important**: If your default WSL distribution is Ubuntu 24.04 or another distro, all scripts in `scripts/` automatically re-exec inside `Ubuntu-22.04` via `wsl.exe -d Ubuntu-22.04`.

---

## 2. Environment Configuration (`config/env.sh`)

[env.sh](config/env.sh) sets:
- `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` (unsets `CYCLONEDDS_URI`)
- `GAZEBO_MODEL_DATABASE_URI=""` (prevents Gazebo Classic startup stalls attempting online model downloads)
- `ROS_LOCALHOST_ONLY=1` and `ROS_DOMAIN_ID=91`
- `GAZEBO_PLUGIN_PATH` & `GAZEBO_MODEL_PATH` including `/opt/ros/humble/lib` and `go2edu_description/share`
- `set +u` guard around ROS `setup.bash` sourcing to avoid `AMENT_TRACE_SETUP_FILES` unbound variable errors under `set -u`.

---

## 3. Native ext4 Build Layout

Because the source repository resides on `/mnt/e` (NTFS 9P mount), [build.sh](scripts/build.sh) places build/install artifacts on native Linux ext4 for fast compilation and symlink installation:

- **Source base**: `src/` inside this repository
- **Build base**: `~/go2edu_ws_build/build`
- **Install base**: `~/go2edu_ws_build/install`

### Verify Dependencies & Build

```bash
# Check ROS 2 packages, Gazebo plugins, and Python modules (numpy, yaml, pytest)
bash scripts/setup.sh

# Build all 11 packages
bash scripts/build.sh
```

### Run Unit Tests

```bash
bash scripts/run_all_tests.sh --unit-only
```

---

## 4. Troubleshooting

| Symptom | Cause | Resolution |
| :--- | :--- | :--- |
| `AMENT_TRACE_SETUP_FILES: unbound variable` | Sourcing ROS setup with `set -u` active | Source `go2edu_ws/config/env.sh` instead of raw `/opt/ros/humble/setup.bash` |
| `gzserver` hangs on launch | Gazebo trying to contact `models.gazebosim.org` | Ensure `export GAZEBO_MODEL_DATABASE_URI=""` (handled by `env.sh`) |
| `ros2` / `pytest` missing in default shell | Default WSL distro is not `Ubuntu-22.04` | Use `wsl.exe -d Ubuntu-22.04` or invoke `scripts/*.sh` directly |
| Residual `gzserver` locking `/clock` or ports | Previous run interrupted | Run `pkill -9 -f gzserver` or use `run_all_tests.sh` (`trap` cleanup) |
