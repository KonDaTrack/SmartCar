#!/bin/bash
# GLIM on the z-up IMU bag, static T_lidar_imu = T_lidar_base.
set -u
HOST=/home/k/SmartCar/slam-bench/newdata
CONT=/results/newdata
name=glim_zup_static
mkdir -p "$HOST/$name"
docker exec smartcar-slam-bench rm -rf /tmp/dump
docker exec smartcar-slam-bench /ws/tools/slam_bench/env.sh \
  ros2 run glim_ros glim_rosbag \
  "$CONT/calib_lidar_ins_rgb_20261118_v01_zup" \
  --ros-args -p config_path:="$CONT/$name/config" \
  > "$HOST/$name/glim.log" 2>&1 &
pid=$!
sleep 240
docker exec smartcar-slam-bench pkill -INT -f glim_rosbag >/dev/null 2>&1 || true
wait "$pid" || true
sleep 3
docker cp smartcar-slam-bench:/tmp/dump "$HOST/$name/dump" >/dev/null 2>&1 || true
docker exec smartcar-slam-bench rm -rf /tmp/dump
echo "$name lines: $(wc -l < "$HOST/$name/dump/traj_lidar.txt" 2>/dev/null || echo missing)"
