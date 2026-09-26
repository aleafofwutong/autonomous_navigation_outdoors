#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# shellcheck source=setup_m1_remote_sensors.bash
source "$SCRIPT_DIR/setup_m1_remote_sensors.bash"

usage() {
  cat <<'EOF'
Usage:
  ./scripts/start_m1_remote_sensors.sh --check
  ./scripts/start_m1_remote_sensors.sh --check-raw
  ./scripts/start_m1_remote_sensors.sh --shell
  ./scripts/start_m1_remote_sensors.sh --raw-shell
  ./scripts/start_m1_remote_sensors.sh -- COMMAND [ARG...]

Options:
  --check      Validate the optimized C++ gateway /remote streams.
  --check-raw  Validate the full-bandwidth vendor sensor streams.
  --shell      Check optimized streams, then open a configured ROS shell.
  --raw-shell  Check raw streams, then open a configured ROS shell.

With no arguments, --shell is used. The script is receive-only and never
publishes a robot command. A custom endpoint requires matching M1_NX_IP,
M1_NX_ZENOH_PORT, and M1_ZENOH_CONFIG values.
EOF
}

check_endpoint() {
  if ! timeout 3 bash -c ">/dev/tcp/$M1_NX_IP/$M1_NX_ZENOH_PORT" \
      2>/dev/null; then
    echo "Cannot reach NX Zenoh router at $M1_NX_IP:$M1_NX_ZENOH_PORT" >&2
    echo "Check the robot Wi-Fi/Ethernet route before starting the link." >&2
    return 1
  fi
}

check_streams() {
  local profile="$1"
  check_endpoint
  echo "NX Zenoh router reachable at $M1_NX_IP:$M1_NX_ZENOH_PORT"
  if [[ "$profile" == optimized ]]; then
    /usr/bin/python3 "$SCRIPT_DIR/m1_remote_sensor_check.py" --optimized
  else
    /usr/bin/python3 "$SCRIPT_DIR/m1_remote_sensor_check.py"
  fi
}

mode="${1:---shell}"
case "$mode" in
  -h|--help)
    usage
    ;;
  --check)
    shift
    if (($#)); then
      echo "--check does not accept additional arguments" >&2
      exit 2
    fi
    check_streams optimized
    ;;
  --check-raw)
    shift
    if (($#)); then
      echo "--check-raw does not accept additional arguments" >&2
      exit 2
    fi
    check_streams raw
    ;;
  --shell)
    shift
    if (($#)); then
      echo "--shell does not accept additional arguments" >&2
      exit 2
    fi
    check_streams optimized
    echo
    echo "Remote sensor ROS environment is active. Exit the shell to close it."
    export PS1="[m1-sensors] ${PS1:-\\u@\\h:\\w\\$ }"
    exec bash --noprofile --norc -i
    ;;
  --raw-shell)
    shift
    if (($#)); then
      echo "--raw-shell does not accept additional arguments" >&2
      exit 2
    fi
    check_streams raw
    echo
    echo "Raw sensor ROS environment is active. Exit the shell to close it."
    export PS1="[m1-raw-sensors] ${PS1:-\\u@\\h:\\w\\$ }"
    exec bash --noprofile --norc -i
    ;;
  --)
    shift
    if (($# == 0)); then
      echo "A command is required after --" >&2
      exit 2
    fi
    check_endpoint
    exec "$@"
    ;;
  *)
    echo "Unknown option: $mode" >&2
    usage >&2
    exit 2
    ;;
esac
