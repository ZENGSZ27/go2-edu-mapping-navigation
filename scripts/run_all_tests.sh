#!/usr/bin/env bash
# Automated test & headless Gazebo benchmark suite for go2edu_ws (Ubuntu-22.04).
# Usage:
#   run_all_tests.sh [--unit-only] [--scenarios A,B,C,D,E] [--trials 1] [--planner smac2d] [--controller mppi_omni]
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

UNIT_ONLY=0
SCENARIOS="A,B,C,D,E"
TRIALS=1
PLANNER="smac2d"
CONTROLLER="mppi_omni"
LOCALIZATION_MODE="amcl"
PIPELINE="optimized"
OUTPUT_DIR="$WS_DIR/results"
TAG="run_all_tests"
EVALUATE_JSON=""

while [[ $# -gt 0 ]]; do
    case "$1" in
        --unit-only)
            UNIT_ONLY=1
            shift
            ;;
        --scenarios)
            SCENARIOS="$2"
            shift 2
            ;;
        --trials)
            TRIALS="$2"
            shift 2
            ;;
        --planner)
            PLANNER="$2"
            shift 2
            ;;
        --controller)
            CONTROLLER="$2"
            shift 2
            ;;
        --localization-mode)
            LOCALIZATION_MODE="$2"
            shift 2
            ;;
        --pipeline)
            PIPELINE="$2"
            shift 2
            ;;
        --output-dir)
            OUTPUT_DIR="$2"
            shift 2
            ;;
        --tag)
            TAG="$2"
            shift 2
            ;;
        --evaluate-json)
            EVALUATE_JSON="$2"
            shift 2
            ;;
        -h|--help)
            sed -n '2,4p' "$0" | sed 's/^# \?//'
            exit 0
            ;;
        *)
            echo "[ERROR] Unknown argument: $1" >&2
            exit 2
            ;;
    esac
done

echo "=== [1/3] Running colcon test across go2edu_ws ==="
colcon test \
    --base-paths "$WS_DIR/src" \
    --build-base "$GO2EDU_BUILD_BASE" \
    --install-base "$GO2EDU_INSTALL_BASE" \
    --event-handlers console_direct+
colcon test-result --test-result-base "$GO2EDU_BUILD_BASE" --verbose

echo "=== [2/3] Running pytest unit suites ==="
python3 -m pytest \
    "$WS_DIR/src/go2edu_benchmark/tests" \
    "$WS_DIR/src/go2edu_state_adapter/test" \
    "$WS_DIR/src/go2edu_safety/test" \
    "$WS_DIR/src/go2edu_sport_bridge/test" \
    "$WS_DIR/src/go2edu_gazebo/test" \
    "$WS_DIR/src/go2edu_mapping/test" \
    "$WS_DIR/src/go2edu_navigation/test" \
    "$WS_DIR/src/go2edu_bringup/test" \
    -v

if [[ -n "$EVALUATE_JSON" ]]; then
    echo "=== [3/3] Evaluating saved benchmark acceptance JSON ($EVALUATE_JSON) ==="
    python3 "$WS_DIR/src/go2edu_benchmark/scripts/run_scenario_benchmark.py" \
        --evaluate-json "$EVALUATE_JSON" \
        --output-dir "$OUTPUT_DIR" \
        --tag "$TAG"
    exit $?
fi

if [[ "$UNIT_ONLY" -eq 1 ]]; then
    echo "=== [--unit-only] Skipping Gazebo benchmark scenarios ==="
    exit 0
fi

echo "=== [3/3] Running automated headless Gazebo scenarios ($SCENARIOS, trials=$TRIALS) ==="
python3 "$WS_DIR/src/go2edu_benchmark/scripts/run_scenario_benchmark.py" \
    --scenario "$SCENARIOS" \
    --trials "$TRIALS" \
    --planner "$PLANNER" \
    --controller "$CONTROLLER" \
    --localization-mode "$LOCALIZATION_MODE" \
    --pipeline "$PIPELINE" \
    --sim-mode quadruped \
    --output-dir "$OUTPUT_DIR" \
    --tag "$TAG"
