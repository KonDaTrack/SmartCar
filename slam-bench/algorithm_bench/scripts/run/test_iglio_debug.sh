#!/bin/bash
set +u
source /opt/ros/humble/setup.bash
source /lio_ws/install/setup.bash
out=/results/lio_runs/iglio_debug
rm -rf "$out"; mkdir -p "$out"
python3 /lio_ws/tools/record_odom.py /lio/odometry "$out/odom.tum" > "$out/rec.log" 2>&1 &
rec=$!
ros2 run ig_lio ig_lio_node --ros-args --params-file /lio_ws/configs/iglio_static.yaml \
  -p odom/debug:=true > "$out/node.log" 2>&1 &
node=$!
sleep 2
timeout 30 ros2 bag play /results/newdata/calib_lidar_ins_rgb_20261118_v01_prepared \
  --clock > "$out/play.log" 2>&1
sleep 1
kill -INT "$rec" "$node" 2>/dev/null
sleep 1
kill -9 "$rec" "$node" 2>/dev/null
pkill -9 -f ig_lio_node 2>/dev/null
pkill -9 -f record_odom.py 2>/dev/null
echo "lines $(wc -l < "$out/odom.tum")"
