#!/usr/bin/env bash
set -eo pipefail

WORKSPACE=/home/nvidia/m1_terrain_calibration_ws
VENDOR_PREFIX=/home/nvidia/codex4nav/track_nav_ws/vendor/nx_humble

source /opt/ros/humble/setup.bash
source "$WORKSPACE/install/setup.bash"
set -u

export ROS_DOMAIN_ID=24
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_SESSION_CONFIG_URI="$WORKSPACE/config/zenoh_session.json5"
export LD_LIBRARY_PATH="$VENDOR_PREFIX/lib:$VENDOR_PREFIX/opt/zenoh_cpp_vendor/lib:${LD_LIBRARY_PATH:-}"
export AMENT_PREFIX_PATH="$VENDOR_PREFIX:${AMENT_PREFIX_PATH:-}"

exec ros2 launch fastlio_terrain_navigation orin_ribbon_preview.launch.py
