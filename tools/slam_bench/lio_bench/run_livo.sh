#!/bin/bash
# Run FAST-LIVO2 on the prepared ROS1 bag.
# usage: run_livo.sh <static|calib> <livo|lio> [seconds]
set +u
var=$1
mode=${2:-livo}
limit=${3:-420}
source /opt/ros/noetic/setup.bash
source /livo_ws/devel/setup.bash

out=/results/livo_runs/fastlivo2_${var}_${mode}
rm -rf "$out"; mkdir -p "$out"
seq="fastlivo2_${var}_${mode}"
RES=/livo_ws/src/FAST-LIVO2/Log/result
rm -f "$RES/${seq}.txt"
mkdir -p "$RES"

cp "/results/livo_cfg/fastlivo2_${var}_${mode}.yaml" /livo_ws/cfg.yaml
cp /results/livo_cfg/camera_pinhole.yaml /livo_ws/camera_pinhole.yaml
sed -i "s|seq_name: \"smartcar\"|seq_name: \"${seq}\"|" /livo_ws/cfg.yaml

cat > /livo_ws/run.launch <<EOF
<launch>
  <rosparam command="load" file="/livo_ws/cfg.yaml" />
  <node pkg="fast_livo" type="fastlivo_mapping" name="laserMapping" output="screen">
    <rosparam file="/livo_ws/camera_pinhole.yaml" />
  </node>
</launch>
EOF

roslaunch /livo_ws/run.launch > "$out/node.log" 2>&1 &
node=$!
sleep 4

timeout "$limit" rosbag play /results/livo_bag/calib_lidar_ins_rgb_20261118_v01_livo.bag \
  --clock --rate 1 > "$out/play.log" 2>&1
sleep 3

kill -INT "$node" 2>/dev/null
sleep 3
pkill -9 -f fastlivo_mapping 2>/dev/null
pkill -9 -f roslaunch 2>/dev/null
sleep 1

cp "$RES/${seq}.txt" "$out/odom.tum" 2>/dev/null
echo "fastlivo2_${var}_${mode}: poses $(wc -l < "$out/odom.tum" 2>/dev/null || echo 0)"
