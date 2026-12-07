#!/usr/bin/env bash
# Launch Go2 EDU Nav2 navigation stack in Ubuntu-22.04.
# Usage:
#   start_navigation.sh [planner:=navfn|smac2d] [controller:=mppi_omni|mppi_diff|rpp] [localization_mode:=amcl|slam_toolbox] [map:=/path/to/map.yaml]
#   start_navigation.sh --with-sim --headless --world world_03_static_obstacles --map /path/to/map.yaml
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
source "$WS_DIR/config/env.sh" runtime

if [[ ! -f "$GO2EDU_INSTALL_BASE/setup.bash" ]]; then
    echo "[ERROR] Workspace not built yet: $GO2EDU_INSTALL_BASE/setup.bash not found." >&2
    echo "Run: bash $WS_DIR/scripts/build.sh" >&2
    exit 1
fi

with_sim=0
launch_args=()

while [[ $# -gt 0 ]]; do
    case "$1" in
        -h|--help)
            sed -n '2,5p' "$0" | sed 's/^# \?//'
            exit 0
            ;;
        --with-sim)
            with_sim=1
            shift
            ;;
        --headless)
            with_sim=1
            launch_args+=("gui:=false" "rviz:=false")
            shift
            ;;
        --world)
            shift
            [[ $# -gt 0 ]] || { echo "[ERROR] --world requires a value" >&2; exit 2; }
            with_sim=1
            launch_args+=("world:=$1")
            shift
            ;;
        --planner)
            shift
            [[ $# -gt 0 ]] || { echo "[ERROR] --planner requires navfn|smac2d" >&2; exit 2; }
            launch_args+=("planner:=$1")
            shift
            ;;
        --controller)
            shift
            [[ $# -gt 0 ]] || { echo "[ERROR] --controller requires mppi_omni|mppi_diff|rpp" >&2; exit 2; }
            launch_args+=("controller:=$1")
            shift
            ;;
        --localization-mode)
            shift
            [[ $# -gt 0 ]] || { echo "[ERROR] --localization-mode requires amcl|slam_toolbox" >&2; exit 2; }
            launch_args+=("localization_mode:=$1")
            shift
            ;;
        --map)
            shift
            [[ $# -gt 0 ]] || { echo "[ERROR] --map requires a .yaml path" >&2; exit 2; }
            launch_args+=("map:=$1")
            shift
            ;;
        --posegraph)
            shift
            [[ $# -gt 0 ]] || { echo "[ERROR] --posegraph requires a path" >&2; exit 2; }
            launch_args+=("posegraph:=$1")
            shift
            ;;
        *:=*)
            if [[ "$1" == world:=* || "$1" == gui:=* || "$1" == sim_mode:=* ]]; then
                with_sim=1
            fi
            launch_args+=("$1")
            shift
            ;;
        *)
            launch_args+=("$1")
            shift
            ;;
    esac
done

if [[ "$with_sim" -eq 1 ]]; then
    exec env --default-signal=INT ros2 launch --noninteractive go2edu_bringup full_system.launch.py mode:=navigation "${launch_args[@]}"
else
    exec env --default-signal=INT ros2 launch --noninteractive go2edu_bringup navigation.launch.py "${launch_args[@]}"
fi
