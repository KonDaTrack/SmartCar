#!/bin/bash
set -e
source /ws/devel/setup.bash
roscore >/tmp/roscore.log 2>&1 &
ROSCORE_PID=$!
trap 'kill $ROSCORE_PID 2>/dev/null || true; kill $LAUNCH_PID 2>/dev/null || true; kill $PLAY_PID 2>/dev/null || true' EXIT
sleep 2
rosparam set /use_sim_time true
roslaunch vins smartcar.launch >/tmp/vins_node.log 2>&1 &
LAUNCH_PID=$!
sleep 3
rosbag play --clock --quiet "$1" >/tmp/vins_play.log 2>&1 &
PLAY_PID=$!
wait $PLAY_PID || true
sleep 5
echo ===TD_LINES===
grep -E "td |td:|time offset|Time offset" /tmp/vins_node.log | tail -40
echo ===TAIL===
tail -80 /tmp/vins_node.log
