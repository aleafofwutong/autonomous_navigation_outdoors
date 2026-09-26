#!/usr/bin/env bash
set -eo pipefail

WORKSPACE=/home/robot/m1_sensor_gateway_ws
ROS_LOG_DIR="$WORKSPACE/log/ros"

mkdir -p "$ROS_LOG_DIR"
export ROS_LOG_DIR

source /opt/runtime/env.bash
source /opt/robot/robot-sensors/install/setup.bash
source "$WORKSPACE/install/setup.bash"

# The vendor runtime points ROS_LOG_DIR at root-owned /tmp/log. Restore the
# gateway's user-writable directory after sourcing that environment.
export ROS_LOG_DIR="$WORKSPACE/log/ros"

# The estimator will relock after a host-clock step, but waiting here avoids
# publishing an avoidable provisional epoch during early boot.
if command -v chronyc >/dev/null 2>&1; then
  timeout 30 chronyc waitsync 10 0.01 >/dev/null 2>&1 || true
fi

exec ros2 launch fastlio_terrain_navigation_cpp sensor_gateway.launch.py
