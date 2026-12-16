#!/usr/bin/env bash
# Record everything needed to attribute the fixed-route stop.
#
# Native ROS 1 (Melodic) on the vehicle; does not use Docker.
#
#   ./record_nav.sh                 # full run: raw lidar + rosbag + monitor
#   LIGHT=1 ./record_nav.sh         # low overhead: no raw lidar/clouds
#   FULL=1  ./record_nav.sh         # also record filtered/cluster point clouds
#   RUN_ROOT=/media/usb ./record_nav.sh
#
# The script waits for Enter (or Ctrl-C) and then finalizes the bag with
# SIGINT so the rosbag index is written.
set -u

HERE=$(cd "$(dirname "$0")" && pwd)
RUN_ROOT=${RUN_ROOT:-"$HOME/nav_repro"}
RUN_DIR=${RUN_DIR:-"$RUN_ROOT/run_$(date +%Y%m%d_%H%M%S)"}
BAG_DIR="$RUN_DIR/bag"
LOG_DIR="$RUN_DIR/logs"
CSV_DIR="$RUN_DIR/csv"
mkdir -p "$BAG_DIR" "$LOG_DIR" "$CSV_DIR"

# ---- environment ---------------------------------------------------------
if ! command -v rostopic >/dev/null 2>&1; then
    for setup in /opt/ros/melodic/setup.bash /opt/ros/noetic/setup.bash; do
        if [ -f "$setup" ]; then
            # shellcheck disable=SC1090
            . "$setup"
            break
        fi
    done
fi
if [ -n "${EXTRA_SETUP:-}" ] && [ -f "$EXTRA_SETUP" ]; then
    # shellcheck disable=SC1090
    . "$EXTRA_SETUP"
fi

if ! command -v rostopic >/dev/null 2>&1 || ! command -v rosbag >/dev/null 2>&1; then
    echo "ERROR: ROS 1 tools not found. Source /opt/ros/melodic/setup.bash first." >&2
    exit 1
fi
if ! timeout 5 rostopic list >/dev/null 2>&1; then
    echo "ERROR: ROS master not reachable. Start the navigation system first." >&2
    exit 1
fi

PYTHON_BIN=$(command -v python || command -v python3)
if [ -z "$PYTHON_BIN" ]; then
    echo "ERROR: no python interpreter found." >&2
    exit 1
fi

# ---- disk space ----------------------------------------------------------
AVAIL_KB=$(df -Pk "$RUN_ROOT" | awk 'NR==2 {print $4}')
if [ "${AVAIL_KB:-0}" -lt 8388608 ] && [ "${FORCE:-0}" != "1" ]; then
    echo "WARNING: less than 8 GB free under $RUN_ROOT." >&2
    echo "         Raw lidar recording can be several GB per run." >&2
    echo "         Free space or set FORCE=1 to continue." >&2
    exit 1
fi

# ---- wait for the nav stack ---------------------------------------------
for _ in $(seq 1 60); do
    if rostopic list 2>/dev/null | grep -qx /rosout; then
        break
    fi
    sleep 1
done

# ---- preflight snapshot --------------------------------------------------
echo "Running preflight snapshot..."
if ! bash "$HERE/preflight.sh" "$RUN_DIR/preflight" > "$LOG_DIR/preflight.out" 2>&1; then
    echo "WARNING: preflight failed, see $LOG_DIR/preflight.out" >&2
fi

# ---- topic list ----------------------------------------------------------
TOPICS=$(bash "$HERE/list_topics.sh" | awk 'NF && !seen[$0]++')
if [ -z "$TOPICS" ]; then
    echo "ERROR: no matching topics to record." >&2
    exit 1
fi
printf '%s\n' "$TOPICS" > "$LOG_DIR/recorded_topics.txt"

# ---- start monitors ------------------------------------------------------
"$PYTHON_BIN" "$HERE/monitor.py" --out-dir "$CSV_DIR" \
    --threshold "${POSE_JUMP_THRESHOLD:-0.5}" \
    > "$LOG_DIR/monitor.out" 2>&1 &
MON_PID=$!

bash "$HERE/system_monitor.sh" "$LOG_DIR/system.log" "${SYS_INTERVAL:-2}" &
SYS_PID=$!

# Rosbag must be interrupted with SIGINT so it writes the index.
rosbag record -O "$BAG_DIR/nav.bag" $TOPICS > "$LOG_DIR/rosbag.out" 2>&1 &
BAG_PID=$!

DONE=0
cleanup() {
    trap - EXIT INT TERM
    [ "$DONE" = "1" ] && return
    DONE=1
    echo ""
    echo "Stopping rosbag and monitors..."
    kill -INT "$BAG_PID" 2>/dev/null
    for _ in $(seq 1 30); do
        kill -0 "$BAG_PID" 2>/dev/null || break
        sleep 0.5
    done
    kill -TERM "$BAG_PID" 2>/dev/null
    kill -INT "$MON_PID" 2>/dev/null
    kill -TERM "$SYS_PID" 2>/dev/null
    wait 2>/dev/null

    rosbag info "$BAG_DIR/nav.bag" > "$LOG_DIR/rosbag_info.txt" 2>&1
    "$PYTHON_BIN" "$HERE/analyze_pose_csv.py" "$RUN_DIR" \
        --threshold "${POSE_JUMP_THRESHOLD:-0.5}" \
        > "$LOG_DIR/summary.txt" 2>&1
    bash "$HERE/extract_logs.sh" "$RUN_DIR" > "$LOG_DIR/extract_logs.out" 2>&1 || true

    echo ""
    echo "Run directory: $RUN_DIR"
    echo "  topics      : $LOG_DIR/recorded_topics.txt"
    echo "  bag info    : $LOG_DIR/rosbag_info.txt"
    echo "  summary     : $LOG_DIR/summary.txt"
    echo "  nav logs    : $LOG_DIR/nav_rosout.txt"
    echo "  monitor     : $LOG_DIR/monitor.out"
    echo "  system load : $LOG_DIR/system.log"
    [ -f "$LOG_DIR/summary.txt" ] && cat "$LOG_DIR/summary.txt"
}
trap cleanup EXIT INT TERM

echo ""
echo "======================================================================"
echo "Recording with PID bag=$BAG_PID monitor=$MON_PID sys=$SYS_PID"
echo "Run dir: $RUN_DIR"
echo "Topics :"
printf '  %s\n' $TOPICS
echo ""
echo "Now reproduce the stop in the nav UI. In another terminal mark events:"
echo "  $HERE/mark.sh \"stopped at the usual place\""
echo ""
echo "Press Enter (or Ctrl-C) to stop and finalize the bag."
echo "======================================================================"
read -r _ || true
cleanup
