#!/usr/bin/env bash
# Launch Go2 EDU real-robot SLAM Toolbox mapping (CycloneDDS + calibrated L1 v5 bridge) in Ubuntu-22.04.
# Usage:
#   start_real_mapping.sh [--no-rviz] [--offline] [ros2_launch_args...]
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

offline=0
launch_args=()
for arg in "$@"; do
    case "$arg" in
        -h|--help)
            sed -n '2,4p' "$0" | sed 's/^# \?//'
            exit 0
            ;;
        --offline)
            offline=1
            ;;
        --no-rviz)
            launch_args+=("rviz:=false")
            ;;
        *)
            launch_args+=("$arg")
            ;;
    esac
done

if [[ "$offline" -eq 1 ]]; then
    # shellcheck disable=SC1091
    source "$WS_DIR/config/env_real.sh" --offline
else
    # shellcheck disable=SC1091
    source "$WS_DIR/config/env_real.sh"
    if ! ping -I "$GO2EDU_REAL_IFACE" -c 1 -W 1 192.168.123.161 >/dev/null 2>&1; then
        echo "[ERROR] Go2 EDU (192.168.123.161) unreachable on $GO2EDU_REAL_IFACE. Check power/Ethernet." >&2
        exit 1
    fi
fi

exec env --default-signal=INT ros2 launch --noninteractive go2edu_bringup real_robot.launch.py mode:=mapping "${launch_args[@]}"
