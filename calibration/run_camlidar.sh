#!/bin/bash
set -e
source /ws/devel/setup.bash
roscore_log=/tmp/roscore.log
roscore >"$roscore_log" 2>&1 &
ROSCORE_PID=$!
trap 'kill $ROSCORE_PID 2>/dev/null || true; kill $LAUNCH_PID 2>/dev/null || true; kill $PLAY_PID 2>/dev/null || true' EXIT
sleep 2
rosparam set /use_sim_time true
roslaunch cam_lidar_calibration run_headless.launch >/tmp/cam_lidar_node.log 2>&1 &
LAUNCH_PID=$!
sleep 3
python3 /calibration/drive_camlidar.py >/tmp/cam_lidar_driver.log 2>&1 &
DRIVER_PID=$!
sleep 1
rosbag play --clock --quiet "$1" >/tmp/rosbag_play.log 2>&1 &
PLAY_PID=$!
wait $PLAY_PID || true
wait $DRIVER_PID || true
sleep 1
tail -80 /tmp/cam_lidar_driver.log
echo ===NODE===
tail -120 /tmp/cam_lidar_node.log
