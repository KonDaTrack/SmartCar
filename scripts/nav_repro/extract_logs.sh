#!/usr/bin/env bash
# Export /rosout from the recorded bag and surface localization / stop messages.
#
# Usage: extract_logs.sh <run_dir>
set -u

RUN_DIR=${1:-}
if [ -z "$RUN_DIR" ] || [ ! -f "$RUN_DIR/bag/nav.bag" ]; then
    echo "ERROR: usage: extract_logs.sh <run_dir> (bag/nav.bag not found)" >&2
    exit 1
fi

OUT="$RUN_DIR/logs/nav_rosout.txt"
TMP="$RUN_DIR/logs/rosout_all.txt"

# rostopic echo can read a bag without a running master.
rostopic echo -b "$RUN_DIR/bag/nav.bag" -p /rosout > "$TMP" 2>/dev/null || true

{
    echo "== current_pose_monitor / localization =="
    grep -aiE 'current_pose_monitor|Dist of current pose|localiz|ndt|match|regist|converg|score' "$TMP" | tail -200
    echo
    echo "== stop / obstacle / state machine =="
    grep -aiE 'obstacle|state_machine|pause|stop|brake|collision|ultrasonic|UserCmd' "$TMP" | tail -200
    echo
    echo "== errors / warnings =="
    grep -aiE 'error|warn|fail|timeout|exception|dropped' "$TMP" | tail -200
} > "$OUT" 2>&1

echo "Wrote $OUT"
