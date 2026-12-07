#!/usr/bin/env bash
# Real-robot CycloneDDS environment configuration for go2edu_ws (Ubuntu-22.04, ROS 2 Humble).
# Usage: source /path/to/go2edu_ws/config/env_real.sh [--offline]

_GO2EDU_REAL_MODE="real"
if [[ "${1:-}" == "--offline" ]]; then
    _GO2EDU_REAL_MODE="offline"
fi

_GO2EDU_ENV_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GO2EDU_WS_DIR="$(cd "$_GO2EDU_ENV_DIR/.." && pwd)"
export GO2EDU_BUILD_BASE="${GO2EDU_BUILD_BASE:-$HOME/go2edu_ws_build/build}"
export GO2EDU_INSTALL_BASE="${GO2EDU_INSTALL_BASE:-$HOME/go2edu_ws_build/install}"
export UNITREE_ROS2_INSTALL="${UNITREE_ROS2_INSTALL:-$HOME/unitree_go2w_ws/unitree_ros2/cyclonedds_ws/install}"

_GO2EDU_HAD_NOUNSET=0
if [[ $- == *u* ]]; then
    _GO2EDU_HAD_NOUNSET=1
fi

set +u
if [[ -f /opt/ros/humble/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
fi
if [[ -f "$UNITREE_ROS2_INSTALL/setup.bash" ]]; then
    # shellcheck disable=SC1090
    source "$UNITREE_ROS2_INSTALL/setup.bash"
fi
if [[ -f "$GO2EDU_INSTALL_BASE/setup.bash" ]]; then
    # shellcheck disable=SC1090
    source "$GO2EDU_INSTALL_BASE/setup.bash"
fi
if [[ "$_GO2EDU_HAD_NOUNSET" -eq 1 ]]; then
    set -u
fi

export QT_X11_NO_MITSHM="${QT_X11_NO_MITSHM:-1}"
export MESA_D3D12_DEFAULT_ADAPTER_NAME="${MESA_D3D12_DEFAULT_ADAPTER_NAME:-NVIDIA}"
export GALLIUM_DRIVER="${GALLIUM_DRIVER:-d3d12}"

if [[ "$_GO2EDU_REAL_MODE" == "offline" ]]; then
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-95}"
    export ROS_LOCALHOST_ONLY=1
    unset CYCLONEDDS_URI
else
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    GO2EDU_REAL_IFACE="$(ip -o -4 addr show up | awk '$4 ~ /^192\.168\.123\./ {print $2; exit}')"
    if [[ -z "$GO2EDU_REAL_IFACE" ]]; then
        echo "[ERROR] No active 192.168.123.x interface found. Connect Go2 EDU Ethernet or pass --offline." >&2
        return 1 2>/dev/null || exit 1
    fi
    if ! ip -o route show 224.0.0.0/4 dev "$GO2EDU_REAL_IFACE" | grep -q '^224\.0\.0\.0/4'; then
        sudo ip route replace 224.0.0.0/4 dev "$GO2EDU_REAL_IFACE"
    fi
    if (( $(sysctl -n net.core.rmem_max) < 4194304 )); then
        sudo sysctl -qw net.core.rmem_max=16777216 net.core.rmem_default=2097152
    fi
    export GO2EDU_REAL_IFACE
    export ROS_DOMAIN_ID=0
    export ROS_LOCALHOST_ONLY=0
    export CYCLONEDDS_URI="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name=\"$GO2EDU_REAL_IFACE\" priority=\"default\" multicast=\"default\"/></Interfaces><MaxMessageSize>65500B</MaxMessageSize></General><Internal><SocketReceiveBufferSize min=\"4MB\"/></Internal></Domain></CycloneDDS>"
fi

unset _GO2EDU_REAL_MODE _GO2EDU_ENV_DIR _GO2EDU_HAD_NOUNSET
