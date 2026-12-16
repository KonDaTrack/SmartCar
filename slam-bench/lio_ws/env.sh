#!/bin/bash
set +u
source /opt/ros/humble/setup.bash
source /lio_ws/install/setup.bash
exec "$@"
