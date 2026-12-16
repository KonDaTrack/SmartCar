#!/bin/bash
set -e

IMAGE=koide3/direct_visual_lidar_calibration:noetic
INPUT=/home/k/SmartCar/calibration/dvlc_input
OUT=/home/k/SmartCar/calibration/dvlc_preprocessed
mkdir -p "$OUT"

# The official image runs as root and sources /root/catkin_ws.
xhost +SI:localuser:root >/dev/null 2>&1 || true

exec docker run --rm -it --net host \
  -e DISPLAY="${DISPLAY:-:1}" \
  -e LIBGL_ALWAYS_SOFTWARE=1 \
  -e QT_QPA_PLATFORM=xcb \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$INPUT":/tmp/input_bags \
  -v "$OUT":/tmp/preprocessed \
  "$IMAGE" bash
