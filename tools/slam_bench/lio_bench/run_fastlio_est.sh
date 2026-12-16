#!/bin/bash
# FAST-LIO with online extrinsic estimation, one init per variant.
set +u
var=$1
source /opt/ros/humble/setup.bash
source /lio_ws/install/setup.bash
out=/results/lio_runs/fastlio_${var}_est
rm -rf "$out"; mkdir -p "$out"
rm -f /lio_ws/src/fast_lio/Log/mat_pre.txt /lio_ws/src/fast_lio/Log/mat_out.txt

python3 /lio_ws/tools/record_odom.py /Odometry "$out/odom.tum" > "$out/recorder.log" 2>&1 &
rec=$!
sleep 1
ros2 run fast_lio fastlio_mapping --ros-args \
  --params-file "/lio_ws/configs/fastlio_${var}_est.yaml" > "$out/node.log" 2>&1 &
node=$!
sleep 3
timeout 420 ros2 bag play /results/newdata/calib_lidar_ins_rgb_20261118_v01_prepared \
  --clock --rate 1 > "$out/play.log" 2>&1
sleep 3
kill -INT "$rec" "$node" 2>/dev/null
sleep 2
kill -9 "$rec" "$node" 2>/dev/null
pkill -9 -f fastlio_mapping 2>/dev/null
pkill -9 -f record_odom.py 2>/dev/null
cp /lio_ws/src/fast_lio/Log/mat_pre.txt "$out/mat_pre.txt" 2>/dev/null
cp /lio_ws/src/fast_lio/Log/mat_out.txt "$out/mat_out.txt" 2>/dev/null
echo "fastlio_${var}_est: odom lines $(wc -l < "$out/odom.tum") log $(wc -l < "$out/mat_pre.txt" 2>/dev/null || echo 0)"
