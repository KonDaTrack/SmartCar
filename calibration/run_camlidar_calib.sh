#!/bin/bash
set -e
source /ws/devel/setup.bash
roscore >/tmp/roscore.log 2>&1 &
ROSCORE_PID=$!
trap 'kill $ROSCORE_PID 2>/dev/null || true; kill $LAUNCH_PID 2>/dev/null || true' EXIT
sleep 2
rosparam set /use_sim_time true
roslaunch cam_lidar_calib smartcar_calib.launch >/tmp/cam_lidar_calib_node.log 2>&1 &
LAUNCH_PID=$!
sleep 3
rosbag play --clock --quiet "$1" >/tmp/rosbag_play.log 2>&1
sleep 2
tail -120 /tmp/cam_lidar_calib_node.log
echo ===RESULTS===
cat /calibration/results/cam_lidar_calib/result.txt 2>/dev/null || true
cat /calibration/results/cam_lidar_calib/result_rpy.txt 2>/dev/null || true
