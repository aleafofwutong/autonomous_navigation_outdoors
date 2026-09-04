#!/usr/bin/env bash
set -euo pipefail

repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
overlay="${repo_root}/third_party/grid_map_overlay"
download_dir="$(mktemp -d /tmp/grid_map_debs.XXXXXX)"
trap 'rm -rf "${download_dir}"' EXIT

echo "Downloading ROS 2 Humble grid_map packages..."
(
  cd "${download_dir}"
  apt-get download \
    ros-humble-grid-map-core \
    ros-humble-grid-map-msgs \
    ros-humble-grid-map-ros \
    ros-humble-grid-map-cv \
    ros-humble-grid-map-rviz-plugin
)

mkdir -p "${overlay}"
touch "${overlay}/COLCON_IGNORE"
for deb in "${download_dir}"/*.deb; do
  dpkg-deb -x "${deb}" "${overlay}"
done

echo "grid_map overlay installed at ${overlay}"
echo "Source scripts/setup_grid_map_overlay.bash after /opt/ros/humble/setup.bash."
