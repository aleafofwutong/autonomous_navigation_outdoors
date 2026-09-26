#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

usage() {
  cat <<'EOF'
Usage: ./scripts/get_m1_lidar_frame.sh [options]

Capture one optimized lidar frame from the robot to this computer.

Options:
  --sensor front|rear  Lidar to capture (default: front)
  --output FILE.npz    Output path (default: timestamped artifacts path)
  --timeout SECONDS    Receive timeout (default: 15)
  -h, --help           Show this help

The script also writes a PLY file next to the NPZ file.
EOF
}

sensor="front"
output=""
capture_timeout="15"
while (($#)); do
  case "$1" in
    --sensor)
      [[ $# -ge 2 ]] || { echo "--sensor requires a value" >&2; exit 2; }
      sensor="$2"
      shift 2
      ;;
    --output)
      [[ $# -ge 2 ]] || { echo "--output requires a value" >&2; exit 2; }
      output="$2"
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

if [[ "$sensor" != "front" && "$sensor" != "rear" ]]; then
  echo "--sensor must be front or rear" >&2
  exit 2
fi
if ! [[ "$capture_timeout" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
  echo "--timeout must be a positive number" >&2
  exit 2
fi

if [[ -z "$output" ]]; then
  stamp="$(date +'%Y%m%d_%H%M%S')"
  output="$REPO_DIR/artifacts/sensor_snapshots/${sensor}_lidar_${stamp}.npz"
fi
if [[ "$output" != *.npz ]]; then
  echo "--output must end with .npz" >&2
  exit 2
fi
mkdir -p "$(dirname "$output")"
ply_output="${output%.npz}.ply"

# shellcheck source=setup_m1_remote_sensors.bash
source "$SCRIPT_DIR/setup_m1_remote_sensors.bash"
trap m1_sensor_link_cleanup EXIT
m1_prepare_sensor_link

topic="/remote/${sensor}_lidar"
/usr/bin/python3 "$SCRIPT_DIR/capture_downsampled_cloud.py" \
  --capture "$output" \
  --ply-output "$ply_output" \
  --topic "$topic" \
  --timeout "$capture_timeout"

echo "NPZ: $output"
echo "PLY: $ply_output"
