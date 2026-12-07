#!/usr/bin/env bash
# Trigger software E-Stop (/go2edu/safety/estop) AND hardware StopMove (API 1003) concurrently
# with bounded timeouts so unavailability of either path never blocks the other.
# Exit codes:
#   0 = both paths succeeded
#   2 = partial success (one path failed/missing/timed out; the other succeeded)
#   1 = both paths failed
# Usage:
#   real_estop.sh [--offline] [--service-timeout SEC] [--pub-timeout SEC] [--json-out PATH]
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

OFFLINE_MODE=0
SRV_TIMEOUT="${GO2EDU_ESTOP_SRV_TIMEOUT:-1.5}"
PUB_TIMEOUT="${GO2EDU_ESTOP_PUB_TIMEOUT:-1.5}"
JSON_OUT="${GO2EDU_ESTOP_JSON_OUT:-}"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --offline)
            OFFLINE_MODE=1
            shift
            ;;
        --service-timeout)
            SRV_TIMEOUT="$2"
            shift 2
            ;;
        --pub-timeout)
            PUB_TIMEOUT="$2"
            shift 2
            ;;
        --json-out)
            JSON_OUT="$2"
            shift 2
            ;;
        -h|--help)
            sed -n '2,9p' "$0" | sed 's/^# \?//'
            exit 0
            ;;
        *)
            echo "[ERROR] Unknown argument: $1" >&2
            exit 3
            ;;
    esac
done

if [[ "$OFFLINE_MODE" -eq 1 ]]; then
    # shellcheck disable=SC1091
    source "$WS_DIR/config/env_real.sh" --offline
else
    # shellcheck disable=SC1091
    source "$WS_DIR/config/env_real.sh"
fi

EXTRA_ARGS=()
if [[ -n "$JSON_OUT" ]]; then
    EXTRA_ARGS+=(--json-out "$JSON_OUT")
fi

PYTHONPATH="$WS_DIR/src/go2edu_sport_bridge:${PYTHONPATH:-}" python3 -m go2edu_sport_bridge.real_estop_cli \
    --service-timeout "$SRV_TIMEOUT" \
    --pub-timeout "$PUB_TIMEOUT" \
    "${EXTRA_ARGS[@]}"
