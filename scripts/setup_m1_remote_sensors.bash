#!/usr/bin/env bash

# Source this file in every terminal that should access the robot ROS graph.
_m1_sensor_script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_m1_sensor_repo_dir="$(cd "$_m1_sensor_script_dir/.." && pwd)"

_m1_ros_setup="${M1_ROS_SETUP:-/opt/ros/humble/setup.bash}"
if [[ ! -r "$_m1_ros_setup" ]]; then
  echo "M1 sensor link: ROS setup not found: $_m1_ros_setup" >&2
  unset _m1_sensor_script_dir _m1_sensor_repo_dir _m1_ros_setup
  return 1
fi

# ROS setup scripts are not nounset-safe on every Humble installation.
_m1_had_nounset=0
case $- in
  *u*) _m1_had_nounset=1; set +u ;;
esac
source "$_m1_ros_setup"
if [[ -r "$_m1_sensor_repo_dir/install/setup.bash" ]]; then
  source "$_m1_sensor_repo_dir/install/setup.bash"
fi
if ((_m1_had_nounset)); then
  set -u
fi

export ROS_DOMAIN_ID="${M1_ROS_DOMAIN_ID:-24}"
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_SESSION_CONFIG_URI="${M1_ZENOH_CONFIG:-$_m1_sensor_script_dir/m1_remote_sensor_client.json5}"
export M1_NX_IP="${M1_NX_IP:-192.168.168.100}"
export M1_NX_ZENOH_PORT="${M1_NX_ZENOH_PORT:-7447}"
export M1_ORIN_IP="${M1_ORIN_IP:-100.68.24.27}"
export M1_ORIN_USER="${M1_ORIN_USER:-nvidia}"

m1_sensor_link_cleanup() {
  if [[ -n "${M1_SENSOR_TUNNEL_CONTROL:-}" ]]; then
    ssh -S "$M1_SENSOR_TUNNEL_CONTROL" -O exit \
      "$M1_ORIN_USER@$M1_ORIN_IP" >/dev/null 2>&1 || true
  fi
  if [[ -n "${M1_SENSOR_TUNNEL_CONFIG:-}" ]]; then
    rm -f -- "$M1_SENSOR_TUNNEL_CONFIG"
  fi
  unset M1_SENSOR_TUNNEL_CONTROL M1_SENSOR_TUNNEL_CONFIG
}

m1_prepare_sensor_link() {
  if timeout 3 bash -c \
      ">/dev/tcp/$M1_NX_IP/$M1_NX_ZENOH_PORT" 2>/dev/null; then
    return 0
  fi
  if ! timeout 3 bash -c ">/dev/tcp/$M1_ORIN_IP/22" 2>/dev/null; then
    echo "Neither NX Zenoh nor Orin SSH is reachable." >&2
    echo "NX: $M1_NX_IP:$M1_NX_ZENOH_PORT" >&2
    echo "Orin: $M1_ORIN_IP:22" >&2
    return 1
  fi

  local local_port temporary_config control_socket
  local_port="$(/usr/bin/python3 -c \
    'import socket; s=socket.socket(); s.bind(("127.0.0.1", 0)); print(s.getsockname()[1]); s.close()')"
  temporary_config="$(mktemp /tmp/m1-zenoh-client.XXXXXX.json5)"
  control_socket="/tmp/m1-zenoh-ssh-${UID}-$$.sock"
  sed -E \
    "s#tcp/[A-Za-z0-9._-]+:[0-9]+#tcp/127.0.0.1:${local_port}#" \
    "$ZENOH_SESSION_CONFIG_URI" >"$temporary_config"

  echo "NX is not directly reachable; opening an SSH tunnel through " \
    "$M1_ORIN_USER@$M1_ORIN_IP." >&2
  ssh -M -S "$control_socket" -fNT \
    -o ExitOnForwardFailure=yes \
    -o ServerAliveInterval=15 \
    -L "127.0.0.1:${local_port}:${M1_NX_IP}:${M1_NX_ZENOH_PORT}" \
    "$M1_ORIN_USER@$M1_ORIN_IP"

  export M1_SENSOR_TUNNEL_CONTROL="$control_socket"
  export M1_SENSOR_TUNNEL_CONFIG="$temporary_config"
  export ZENOH_SESSION_CONFIG_URI="$temporary_config"
}

unset _m1_had_nounset _m1_ros_setup _m1_sensor_repo_dir _m1_sensor_script_dir
