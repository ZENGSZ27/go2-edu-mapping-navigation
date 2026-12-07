#!/usr/bin/env bash
# Save live /map (.yaml/.pgm) and slam_toolbox posegraph (.posegraph/.data) into go2edu_ws/maps/.
# Usage:
#   save_real_map.sh [map_name] [--offline]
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
map_name=""
for arg in "$@"; do
    case "$arg" in
        -h|--help)
            sed -n '2,4p' "$0" | sed 's/^# \?//'
            exit 0
            ;;
        --offline)
            offline=1
            ;;
        *)
            map_name="$arg"
            ;;
    esac
done

if [[ -z "$map_name" ]]; then
    map_name="go2_edu_real_$(date +%Y%m%d_%H%M%S)"
fi

if [[ "$offline" -eq 1 ]]; then
    # shellcheck disable=SC1091
    source "$WS_DIR/config/env_real.sh" --offline
else
    # shellcheck disable=SC1091
    source "$WS_DIR/config/env_real.sh"
fi

mkdir -p "$WS_DIR/maps"
target="$WS_DIR/maps/$map_name"

ros2 run nav2_map_server map_saver_cli -t /map -f "$target" --ros-args -p save_map_timeout:=10.0
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$target'}" >/dev/null 2>&1 || true

test -s "$target.yaml"
test -s "$target.pgm"
echo "[OK] Saved real map: $target.{yaml,pgm}"
