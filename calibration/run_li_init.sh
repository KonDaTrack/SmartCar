#!/bin/bash
set -e
source /ws/devel/setup.bash
roscore >/tmp/roscore.log 2>&1 &
ROSCORE_PID=$!
trap 'kill $ROSCORE_PID 2>/dev/null || true; kill $LAUNCH_PID 2>/dev/null || true; kill $PLAY_PID 2>/dev/null || true' EXIT
sleep 2
rosparam set /use_sim_time true
roslaunch lidar_imu_init smartcar.launch rviz:=false >/tmp/li_init_node.log 2>&1 &
LAUNCH_PID=$!
sleep 3
rosbag play --clock --quiet "$1" >/tmp/li_init_play.log 2>&1 &
PLAY_PID=$!
wait $PLAY_PID || true
sleep 5
echo ===RESULT===
cat /ws/src/LiDAR_IMU_Init/result/Initialization_result.txt 2>/dev/null || true
echo ===LOG===
tail -120 /tmp/li_init_node.log
