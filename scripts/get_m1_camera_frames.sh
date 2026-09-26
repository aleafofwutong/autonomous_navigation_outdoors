#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

usage() {
  cat <<'EOF'
Usage: ./scripts/get_m1_camera_frames.sh [options]

Capture one JPEG frame from both the front and rear robot cameras.

Options:
  --output-dir DIR     Destination directory (default: timestamped artifacts)
  --timeout SECONDS    Per-camera receive timeout (default: 15)
  -h, --help           Show this help
EOF
}

output_dir=""
capture_timeout="15"
while (($#)); do
  case "$1" in
    --output-dir)
      [[ $# -ge 2 ]] || {
        echo "--output-dir requires a value" >&2
        exit 2
      }
      output_dir="$2"
      shift 2
      ;;
    --timeout)
      [[ $# -ge 2 ]] || { echo "--timeout requires a value" >&2; exit 2; }
      capture_timeout="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if ! [[ "$capture_timeout" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
  echo "--timeout must be a positive number" >&2
  exit 2
fi
if [[ -z "$output_dir" ]]; then
  stamp="$(date +'%Y%m%d_%H%M%S')"
  output_dir="$REPO_DIR/artifacts/sensor_snapshots/cameras_$stamp"
fi
mkdir -p "$output_dir"
front_output="$output_dir/front.jpg"
rear_output="$output_dir/rear.jpg"

# shellcheck source=setup_m1_remote_sensors.bash
source "$SCRIPT_DIR/setup_m1_remote_sensors.bash"
trap m1_sensor_link_cleanup EXIT
m1_prepare_sensor_link

/usr/bin/python3 "$SCRIPT_DIR/capture_ros_image.py" \
  /remote/front_camera/image_compressed "$front_output" \
  --compressed --timeout "$capture_timeout" &
front_pid=$!
/usr/bin/python3 "$SCRIPT_DIR/capture_ros_image.py" \
  /remote/rear_camera/image_compressed "$rear_output" \
  --compressed --timeout "$capture_timeout" &
rear_pid=$!

status=0
wait "$front_pid" || status=1
wait "$rear_pid" || status=1
if ((status)); then
  echo "One or both camera captures failed" >&2
  exit 1
fi

echo "Front: $front_output"
echo "Rear:  $rear_output"
