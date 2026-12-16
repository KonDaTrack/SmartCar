#!/bin/bash
# Full benchmark: 4 algorithms x 2 extrinsics.
set +u
pkill -9 -f fastlio_mapping 2>/dev/null
pkill -9 -f pointlio_mapping 2>/dev/null
pkill -9 -f dlio_odom_node 2>/dev/null
pkill -9 -f ig_lio_node 2>/dev/null
pkill -9 -f record_odom.py 2>/dev/null
pkill -9 -f "ros2 bag play" 2>/dev/null
sleep 1
for pair in "fastlio static" "fastlio calib" \
            "pointlio static" "pointlio calib" \
            "dlio static" "dlio calib" \
            "iglio static" "iglio calib"; do
  echo "===== $(date +%H:%M:%S) $pair ====="
  /lio_ws/run_one.sh $pair
  sleep 3
done
echo ALL_RUNS_DONE
