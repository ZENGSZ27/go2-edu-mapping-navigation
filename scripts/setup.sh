#!/usr/bin/env bash
# Idempotent setup and dependency verification for go2edu_ws inside Ubuntu-22.04.
set -euo pipefail

if [ "$(. /etc/os-release && echo "$VERSION_ID")" != "22.04" ]; then
    if [ -t 0 ]; then
        exec wsl.exe -d Ubuntu-22.04 -e /bin/bash "$0" "$@"
    else
        exec wsl.exe -d Ubuntu-22.04 -e /bin/bash "$0" "$@" </dev/null
    fi
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

# shellcheck disable=SC1091
source "$WS_DIR/config/env.sh" build

mkdir -p "$GO2EDU_BUILD_BASE" "$GO2EDU_INSTALL_BASE" \
         "$WS_DIR/maps" "$WS_DIR/logs" "$WS_DIR/results"

missing=0

check_pkg() {
    local pkg="$1"
    if ros2 pkg prefix "$pkg" >/dev/null 2>&1; then
        echo "[OK] ROS package: $pkg"
    else
        echo "[MISSING] ROS package: $pkg" >&2
        missing=$((missing + 1))
    fi
}

check_file() {
    local path="$1"
    if [[ -e "$path" ]]; then
        echo "[OK] File: $path"
    else
        echo "[MISSING] File: $path" >&2
        missing=$((missing + 1))
    fi
}

for pkg in \
    gazebo_ros \
    gazebo_ros2_control \
    controller_manager \
    joint_trajectory_controller \
    joint_state_broadcaster \
    robot_state_publisher \
    xacro \
    champ_base \
    champ_bringup \
    slam_toolbox \
    nav2_bringup
do
    check_pkg "$pkg"
done

for plugin in \
    /opt/ros/humble/lib/libgazebo_ros2_control.so \
    /opt/ros/humble/lib/libgazebo_ros_state.so \
    /opt/ros/humble/lib/libgazebo_ros_planar_move.so \
    /opt/ros/humble/lib/libgazebo_ros_ray_sensor.so \
    /opt/ros/humble/lib/libgazebo_ros_imu_sensor.so \
    /opt/ros/humble/lib/libgazebo_ros_p3d.so
do
    check_file "$plugin"
done

if python3 -c "import numpy, yaml, pytest" >/dev/null 2>&1; then
    echo "[OK] Python modules: numpy, yaml, pytest"
else
    echo "[MISSING] Python modules (numpy, yaml, or pytest)" >&2
    missing=$((missing + 1))
fi

if [[ "$missing" -ne 0 ]]; then
    echo "[ERROR] Setup check failed with $missing missing item(s)." >&2
    exit 1
fi

echo "[SUCCESS] go2edu_ws environment is ready."
echo "  WS_DIR=$WS_DIR"
echo "  BUILD_BASE=$GO2EDU_BUILD_BASE"
echo "  INSTALL_BASE=$GO2EDU_INSTALL_BASE"
