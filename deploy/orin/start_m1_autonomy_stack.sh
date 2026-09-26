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
export M1_TELEOP_PYTHON="$WORKSPACE/.venv-web/bin/python"

children=()
stopping=false

safe_service_call() {
  timeout 3 ros2 service call "$1" "$2" "$3" >/dev/null 2>&1 || true
}

stop_stack() {
  if "$stopping"; then
    return
  fi
  stopping=true
  safe_service_call /navigation/command_gate/set_enabled \
    std_srvs/srv/SetBool '{data: false}'
  safe_service_call /terrain_explorer/set_enabled \
    std_srvs/srv/SetBool '{data: false}'
  safe_service_call /terrain_strategy/arm \
    std_srvs/srv/SetBool '{data: false}'
  safe_service_call /terrain_strategy/release_control \
    std_srvs/srv/Trigger '{}'
  if ((${#children[@]})); then
    kill -TERM "${children[@]}" 2>/dev/null || true
    wait "${children[@]}" 2>/dev/null || true
  fi
}

trap stop_stack EXIT INT TERM

ros2 launch m1_terrain_perception terrain.launch.py &
children+=("$!")

ros2 launch m1_terrain_runtime_monitor monitor.launch.py \
  config:="$WORKSPACE/deploy/orin/m1_terrain_runtime_monitor.yaml" &
children+=("$!")

ros2 run m1_terrain_strategy_switcher strategy_node --ros-args \
  --params-file "$WORKSPACE/install/m1_terrain_strategy_switcher/share/m1_terrain_strategy_switcher/config/strategy.yaml" \
  -p runtime.dry_run:=false -p sdk.auto_connect:=true &
children+=("$!")

ros2 launch fastlio_terrain_navigation orin_exploration_preview.launch.py \
  exploration:=true &
children+=("$!")

ros2 launch m1_terrain_teleop_web teleop_web.launch.py \
  python_executable:="$M1_TELEOP_PYTHON" &
children+=("$!")

# The stack is one safety unit: restart everything if any member exits.
wait -n "${children[@]}"
exit 1
