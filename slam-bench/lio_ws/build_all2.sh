#!/bin/bash
# Build all four LIO packages plus the Livox message package.
set +u
source /opt/ros/humble/setup.bash
cd /lio_ws
for pkg in livox_ros_driver2 fast_lio point_lio direct_lidar_inertial_odometry ig_lio; do
  echo "===== building $pkg ====="
  colcon build --symlink-install --packages-select "$pkg" \
    --cmake-args -DCMAKE_BUILD_TYPE=Release \
    >> /lio_ws/build2.log 2>&1
  echo "$pkg exit=$?"
  if [ -f /lio_ws/install/setup.bash ]; then
    source /lio_ws/install/setup.bash
  fi
done
echo ALL_DONE
