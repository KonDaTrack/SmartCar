#!/usr/bin/env bash
# Append a user annotation to the current run's events.csv.
#
#   ./mark.sh "stopped at the usual place"
#   RUN_DIR=~/nav_repro/run_20261211_140000 ./mark.sh "manual pass"
#
# Run this from a second terminal/tmux pane while record_nav.sh is recording.
set -u

if [ -n "${RUN_DIR:-}" ]; then
    TARGET=$RUN_DIR
else
    TARGET=$(ls -dt "$HOME"/nav_repro/run_* 2>/dev/null | head -1)
fi
if [ -z "${TARGET:-}" ] || [ ! -d "$TARGET" ]; then
    echo "ERROR: no run directory found. Set RUN_DIR=..." >&2
    exit 1
fi

NOTE=${1:-"user mark"}
NOTE=${NOTE//,/;}  # keep the CSV parseable
mkdir -p "$TARGET/csv"
EPOCH=$(date +%s.%N)
printf '%s,%s,USER_MARK,"%s"\n' "$EPOCH" "$EPOCH" "$NOTE" >> "$TARGET/csv/events.csv"
echo "marked [$NOTE] in $TARGET/csv/events.csv"
