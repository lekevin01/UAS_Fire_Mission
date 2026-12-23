#!/usr/bin/env bash
# One-terminal launcher for the laptop side of the hotspot pause test.
#
# Starts MicroXRCEAgent, the mission (fly:=true), and the hotspot bridge in one
# terminal and follows their logs.  Ctrl+C stops all three.
#
# PX4/Gazebo and QGroundControl must already be running.  The Pi live preview
# must already be running on the Pi.  Stop any old mission/bridge terminals
# before using this.

set -eo pipefail

usage() {
    cat <<'EOF'
Usage: bash scripts/run_pause_stack.sh [--pi-url URL] [--resume-after SECONDS] [--include-existing]

Starts:
  1. MicroXRCEAgent udp4 -p 8888
  2. ros2 launch uas_fire_mission mission.launch.xml fly:=true
  3. scripts/hotspot_pause_bridge.py

Options:
  --pi-url URL          Pi live URL; if omitted, the script prompts for it.
  --resume-after SEC    Resume after this many seconds (default: 5).
  --include-existing    Test using hotspot events already on the Pi.
  -h, --help            Show this help.

Prerequisites:
  - PX4 SITL + Gazebo + QGroundControl are already running.
  - Pi live preview is running with --detect.
  - The mission package is built in ~/Workspace/UAS_Fire_Mission/install.

Logs: /tmp/uas-pause-stack/{agent,mission,bridge}.log
EOF
}

PI_URL="${PI_URL:-}"
RESUME_AFTER="5"
INCLUDE_EXISTING=0

while [ "$#" -gt 0 ]; do
    case "$1" in
        --pi-url)
            [ "$#" -ge 2 ] || { echo "--pi-url needs a value." >&2; exit 2; }
            PI_URL="$2"
            shift 2
            ;;
        --resume-after)
            [ "$#" -ge 2 ] || { echo "--resume-after needs a value." >&2; exit 2; }
            RESUME_AFTER="$2"
            shift 2
            ;;
        --include-existing)
            INCLUDE_EXISTING=1
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            usage >&2
            exit 2
            ;;
    esac
done

if [ -z "$PI_URL" ]; then
    read -rp "Paste the Pi URL printed at startup: " PI_URL
fi
if [ -z "$PI_URL" ]; then
    echo "No Pi URL given." >&2
    exit 2
fi
case "$PI_URL" in
    http://*|https://*) ;;
    *) echo "Pi URL must start with http:// or https://." >&2; exit 2 ;;
esac

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOG_DIR="${TMPDIR:-/tmp}/uas-pause-stack"
AGENT_LOG="$LOG_DIR/agent.log"
MISSION_LOG="$LOG_DIR/mission.log"
BRIDGE_LOG="$LOG_DIR/bridge.log"
mkdir -p "$LOG_DIR"
: > "$AGENT_LOG"
: > "$MISSION_LOG"
: > "$BRIDGE_LOG"

# ROS setup scripts assume unset variables are allowed; do not use `set -u`.
source /opt/ros/jazzy/setup.bash
source "$ROOT/install/setup.bash"

for command in MicroXRCEAgent ros2 python3; do
    if ! command -v "$command" >/dev/null 2>&1; then
        echo "Missing command: $command" >&2
        echo "Run: source /opt/ros/jazzy/setup.bash; source $ROOT/install/setup.bash" >&2
        exit 1
    fi
done

cd "$ROOT"

PIDS=()
cleanup() {
    trap - INT TERM EXIT
    echo
    echo "Stopping agent, mission, and bridge..."
    for pid in "${PIDS[@]}"; do
        kill -INT "$pid" 2>/dev/null || true
    done
    sleep 1
    for pid in "${PIDS[@]}"; do
        kill -TERM "$pid" 2>/dev/null || true
    done
    wait 2>/dev/null || true
    echo "Stopped. Logs kept in $LOG_DIR"
}
trap cleanup INT TERM EXIT

echo "Logs: $LOG_DIR"
echo "Starting MicroXRCEAgent..."
MicroXRCEAgent udp4 -p 8888 >"$AGENT_LOG" 2>&1 &
PIDS+=("$!")
sleep 1

echo "Starting mission (fly:=true)..."
ros2 launch uas_fire_mission mission.launch.xml fly:=true >"$MISSION_LOG" 2>&1 &
PIDS+=("$!")

BRIDGE_ARGS=(--pi-url "$PI_URL" --resume-after "$RESUME_AFTER")
if [ "$INCLUDE_EXISTING" -eq 1 ]; then
    BRIDGE_ARGS+=(--include-existing)
fi
echo "Starting hotspot bridge..."
python3 scripts/hotspot_pause_bridge.py "${BRIDGE_ARGS[@]}" >"$BRIDGE_LOG" 2>&1 &
PIDS+=("$!")

echo
echo "PX4/Gazebo and QGroundControl stay in their own windows."
echo "Wait for 'Following the next local waypoint' below, then put a >60 C"
echo "object in view. Ctrl+C stops agent, mission, and bridge."
echo

tail -n 20 -f "$AGENT_LOG" "$MISSION_LOG" "$BRIDGE_LOG"
