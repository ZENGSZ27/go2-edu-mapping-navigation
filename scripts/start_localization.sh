#!/usr/bin/env bash
# Launch Go2 EDU localization (AMCL or SLAM Toolbox) in Ubuntu-22.04.
# Usage:
#   start_localization.sh [localization_mode:=amcl|slam_toolbox] [map:=/path/to/map.yaml]
#   start_localization.sh --mode amcl --map /path/to/map.yaml [--with-sim --headless --world world_02_indoor_corridor]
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
        --mode)
            shift
            [[ $# -gt 0 ]] || { echo "[ERROR] --mode requires amcl|slam_toolbox" >&2; exit 2; }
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
    exec env --default-signal=INT ros2 launch --noninteractive go2edu_bringup full_system.launch.py mode:=localization "${launch_args[@]}"
else
    exec env --default-signal=INT ros2 launch --noninteractive go2edu_bringup localization.launch.py "${launch_args[@]}"
fi
