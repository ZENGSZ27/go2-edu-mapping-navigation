#!/usr/bin/env bash
# Launch Go2 EDU real-robot Nav2 MPPI autonomous navigation (CycloneDDS + hardware sport_bridge) in Ubuntu-22.04.
# Usage:
#   start_real_navigation.sh [map.yaml] [--no-rviz] [--offline] [planner:=smac2d] [controller:=mppi_omni] [localization_mode:=amcl|slam_toolbox]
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
map_file=""
launch_args=()

while [[ $# -gt 0 ]]; do
    case "$1" in
        -h|--help)
            sed -n '2,4p' "$0" | sed 's/^# \?//'
            exit 0
            ;;
        --offline)
            offline=1
            shift
            ;;
        --no-rviz)
            launch_args+=("rviz:=false")
            shift
            ;;
        --map)
            shift
            [[ $# -gt 0 ]] || { echo "[ERROR] --map requires a .yaml path" >&2; exit 2; }
            map_file="$1"
            shift
            ;;
        map:=*)
            map_file="${1#map:=}"
            shift
            ;;
        *:=*)
            launch_args+=("$1")
            shift
            ;;
        *)
            if [[ -z "$map_file" && "$1" != -* ]]; then
                map_file="$1"
            else
                launch_args+=("$1")
            fi
            shift
            ;;
    esac
done

if [[ -z "$map_file" ]]; then
    map_file="$(ls -t "$WS_DIR"/maps/go2_edu_real_*.yaml 2>/dev/null | head -n 1 || true)"
fi
if [[ -z "$map_file" || ! -r "$map_file" ]]; then
    echo "[ERROR] Real map YAML not found. Run start_real_mapping.sh + save_real_map.sh first, or pass map.yaml." >&2
    exit 2
fi
map_file="$(realpath -- "$map_file")"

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

posegraph_file="${map_file%.yaml}.posegraph"
if [[ -f "$posegraph_file" ]]; then
    launch_args+=("posegraph:=$posegraph_file")
fi

exec env --default-signal=INT ros2 launch --noninteractive go2edu_bringup real_robot.launch.py mode:=navigation "map:=$map_file" "${launch_args[@]}"
