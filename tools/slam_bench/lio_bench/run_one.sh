#!/bin/bash
# Run one algorithm on the prepared bag and record its odometry.
# usage: run_one.sh <fastlio|pointlio|dlio|iglio> <static|calib> [test_seconds]
set +u
algo=$1
var=$2
limit=${3:-420}

source /opt/ros/humble/setup.bash
source /lio_ws/install/setup.bash

out=/results/lio_runs/${algo}_${var}
rm -rf "$out"
mkdir -p "$out"

case $algo in
  fastlio)  topic=/Odometry;           exe=fastlio_mapping;  pkg=fast_lio;                      remap="" ;;
  pointlio) topic=/aft_mapped_to_init; exe=pointlio_mapping; pkg=point_lio;                     remap="" ;;
  dlio)     topic=/odom;               exe=dlio_odom_node;   pkg=direct_lidar_inertial_odometry; remap="-r pointcloud:=/lslidar_point_cloud -r imu:=/imu/data" ;;
  iglio)    topic=/lio/odometry;       exe=ig_lio_node;      pkg=ig_lio;                        remap="" ;;
  *) echo "unknown algo $algo"; exit 2 ;;
esac

python3 /lio_ws/tools/record_odom.py "$topic" "$out/odom.tum" > "$out/recorder.log" 2>&1 &
rec=$!
sleep 1

# shellcheck disable=SC2086
ros2 run "$pkg" "$exe" --ros-args --params-file "/lio_ws/configs/${algo}_${var}.yaml" $remap \
  > "$out/node.log" 2>&1 &
node=$!
sleep 3

timeout "$limit" ros2 bag play /results/newdata/calib_lidar_ins_rgb_20261118_v01_prepared \
  --clock --rate 1 > "$out/play.log" 2>&1
sleep 3

kill -INT "$rec" "$node" 2>/dev/null
sleep 2
kill -9 "$rec" "$node" 2>/dev/null
pkill -9 -f "$exe" 2>/dev/null
pkill -9 -f record_odom.py 2>/dev/null
sleep 1

echo "${algo}_${var}: odom lines $(wc -l < "$out/odom.tum")"
