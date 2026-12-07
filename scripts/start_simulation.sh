#!/usr/bin/env bash
# Launch Go2 EDU Gazebo Classic simulation in Ubuntu-22.04.
# Usage:
#   start_simulation.sh [world_file] [gui:=true|false] [rviz:=true|false] [sim_mode:=quadruped|kinematic]
#   start_simulation.sh --headless --world world_05_dynamic_obstacles.world --mode quadruped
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

launch_args=()
has_world=0

while [[ $# -gt 0 ]]; do
    case "$1" in
        -h|--help)
            sed -n '2,5p' "$0" | sed 's/^# \?//'
            exit 0
            ;;
        --headless)
            launch_args+=("gui:=false" "rviz:=false")
            shift
            ;;
        --world)
            shift
            [[ $# -gt 0 ]] || { echo "[ERROR] --world requires a value" >&2; exit 2; }
            w="$1"
            [[ "$w" == *.world ]] || w="${w}.world"
            launch_args+=("world:=$w")
            has_world=1
            shift
            ;;
        --mode)
            shift
            [[ $# -gt 0 ]] || { echo "[ERROR] --mode requires quadruped|kinematic" >&2; exit 2; }
            launch_args+=("sim_mode:=$1")
            shift
            ;;
        world:=*)
            has_world=1
            launch_args+=("$1")
            shift
            ;;
        *:=*)
            launch_args+=("$1")
            shift
            ;;
        *)
            if [[ "$has_world" -eq 0 && "$1" != -* ]]; then
                w="$1"
                [[ "$w" == *.world ]] || w="${w}.world"
                launch_args+=("world:=$w")
                has_world=1
                shift
            else
                launch_args+=("$1")
                shift
            fi
            ;;
    esac
done

exec env --default-signal=INT ros2 launch --noninteractive go2edu_gazebo gazebo.launch.py "${launch_args[@]}"
