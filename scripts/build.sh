#!/usr/bin/env bash
# Build go2edu_ws inside Ubuntu-22.04 using native WSL2 ext4 build/install paths.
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

mkdir -p "$HOME/go2edu_ws_build/build" "$HOME/go2edu_ws_build/install"

colcon build \
    --base-paths "$WS_DIR/src" \
    --build-base "$HOME/go2edu_ws_build/build" \
    --install-base "$HOME/go2edu_ws_build/install" \
    --symlink-install \
    "$@"
