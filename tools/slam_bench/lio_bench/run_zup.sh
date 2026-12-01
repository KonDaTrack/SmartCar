#!/bin/bash
# Point-LIO / iG-LIO with IMU rotated into base_link (z up), body = base_link.
set +u
algo=$1
source /opt/ros/humble/setup.bash
source /lio_ws/install/setup.bash
out=/results/lio_runs/${algo}_zup_static
rm -rf "$out"; mkdir -p "$out"

case $algo in
  pointlio) topic=/aft_mapped_to_init; exe=pointlio_mapping; pkg=point_lio ;;
  iglio)    topic=/lio/odometry;       exe=ig_lio_node;      pkg=ig_lio ;;
  *) echo "unknown algo $algo"; exit 2 ;;
esac

python3 /lio_ws/tools/imu_zup_relay.py > "$out/relay.log" 2>&1 &
relay=$!
python3 /lio_ws/tools/record_odom.py "$topic" "$out/odom.tum" > "$out/recorder.log" 2>&1 &
rec=$!
sleep 1
ros2 run "$pkg" "$exe" --ros-args \
  --params-file "/lio_ws/configs/${algo}_zup_static.yaml" > "$out/node.log" 2>&1 &
node=$!
sleep 3
timeout 420 ros2 bag play /results/newdata/calib_lidar_ins_rgb_20261118_v01_prepared \
  --clock --rate 1 > "$out/play.log" 2>&1
sleep 3
kill -INT "$relay" "$rec" "$node" 2>/dev/null
sleep 2
kill -9 "$relay" "$rec" "$node" 2>/dev/null
pkill -9 -f "$exe" 2>/dev/null
pkill -9 -f imu_zup_relay 2>/dev/null
pkill -9 -f record_odom.py 2>/dev/null
echo "${algo}_zup_static: odom lines $(wc -l < "$out/odom.tum")"
