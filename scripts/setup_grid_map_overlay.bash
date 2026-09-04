#!/usr/bin/env bash

grid_map_repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
grid_map_prefix="${grid_map_repo_root}/third_party/grid_map_overlay/opt/ros/humble"
if [[ ! -d "${grid_map_prefix}/share/grid_map_msgs" ]]; then
  echo "grid_map overlay is missing; run scripts/install_grid_map_overlay.sh" >&2
  return 1 2>/dev/null || exit 1
fi
touch "${grid_map_prefix}/local_setup.bash"

export AMENT_PREFIX_PATH="${grid_map_prefix}${AMENT_PREFIX_PATH:+:${AMENT_PREFIX_PATH}}"
export LD_LIBRARY_PATH="${grid_map_prefix}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
for grid_map_python in "${grid_map_prefix}"/local/lib/python*/dist-packages; do
  if [[ -d "${grid_map_python}" ]]; then
    export PYTHONPATH="${grid_map_python}${PYTHONPATH:+:${PYTHONPATH}}"
  fi
done
