#!/usr/bin/env bash
# Shared environment configuration for go2edu_ws (ROS 2 Humble in Ubuntu-22.04).
# Usage: source /path/to/go2edu_ws/config/env.sh [build|runtime]

_GO2EDU_ENV_MODE="${1:-runtime}"
_GO2EDU_ENV_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GO2EDU_WS_DIR="$(cd "$_GO2EDU_ENV_DIR/.." && pwd)"
export GO2EDU_BUILD_BASE="${GO2EDU_BUILD_BASE:-$HOME/go2edu_ws_build/build}"
export GO2EDU_INSTALL_BASE="${GO2EDU_INSTALL_BASE:-$HOME/go2edu_ws_build/install}"
export GO2W_GAZEBO_INSTALL="${GO2W_GAZEBO_INSTALL:-$HOME/unitree_go2w_ws/go2w_gazebo_ws/install}"

# ROS 2 setup scripts reference AMENT_TRACE_SETUP_FILES without default expansion.
_GO2EDU_HAD_NOUNSET=0
if [[ $- == *u* ]]; then
    _GO2EDU_HAD_NOUNSET=1
fi

set +u
if [[ -f /opt/ros/humble/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
fi
if [[ -f "$GO2W_GAZEBO_INSTALL/setup.bash" ]]; then
    # shellcheck disable=SC1090
    source "$GO2W_GAZEBO_INSTALL/setup.bash"
fi
if [[ "$_GO2EDU_ENV_MODE" != "build" && -f "$GO2EDU_INSTALL_BASE/setup.bash" ]]; then
    # shellcheck disable=SC1090
    source "$GO2EDU_INSTALL_BASE/setup.bash"
fi
if [[ "$_GO2EDU_HAD_NOUNSET" -eq 1 ]]; then
    set -u
fi

export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset CYCLONEDDS_URI
export GAZEBO_MODEL_DATABASE_URI=""

export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-91}"

# WSLg / Qt / OpenGL defaults
export QT_X11_NO_MITSHM="${QT_X11_NO_MITSHM:-1}"
export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}"
export GALLIUM_DRIVER="${GALLIUM_DRIVER:-d3d12}"

# Ensure Gazebo plugin and model paths include ROS Humble and go2edu_ws assets.
if [[ ":${GAZEBO_PLUGIN_PATH:-}:" != *":/opt/ros/humble/lib:"* ]]; then
    export GAZEBO_PLUGIN_PATH="/opt/ros/humble/lib${GAZEBO_PLUGIN_PATH:+:$GAZEBO_PLUGIN_PATH}"
fi
if [[ -d "$GO2EDU_INSTALL_BASE/go2edu_description/share" ]] && \
   [[ ":${GAZEBO_MODEL_PATH:-}:" != *":$GO2EDU_INSTALL_BASE/go2edu_description/share:"* ]]; then
    export GAZEBO_MODEL_PATH="$GO2EDU_INSTALL_BASE/go2edu_description/share${GAZEBO_MODEL_PATH:+:$GAZEBO_MODEL_PATH}"
fi

unset _GO2EDU_ENV_MODE _GO2EDU_ENV_DIR _GO2EDU_HAD_NOUNSET
