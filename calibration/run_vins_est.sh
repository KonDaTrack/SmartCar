#!/bin/bash
set -e
source /ws/devel/setup.bash
roscore >/tmp/roscore.log 2>&1 &
ROSCORE_PID=$!
trap 'kill $ROSCORE_PID 2>/dev/null || true; kill $LAUNCH_PID 2>/dev/null || true; kill $PLAY_PID 2>/dev/null || true' EXIT
sleep 2
rosparam set /use_sim_time true
roslaunch vins smartcar_est.launch >/tmp/vins_est_node.log 2>&1 &
LAUNCH_PID=$!
sleep 3
rosbag play --clock --quiet "$1" >/tmp/vins_est_play.log 2>&1 &
PLAY_PID=$!
wait $PLAY_PID || true
sleep 5
echo ===EXTRINSIC===
cat /calibration/results/vins_extrinsic/extrinsic_parameter.csv 2>/dev/null || true
echo ===TD===
grep -E "td " /tmp/vins_est_node.log | tail -10
echo ===TAIL===
tail -60 /tmp/vins_est_node.log
