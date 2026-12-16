#!/bin/bash
# Build all four LIO packages plus the Livox message package.
set -eo pipefail
source /opt/ros/humble/setup.bash
cd /lio_ws
colcon build --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  2>&1 | tee /lio_ws/build.log
