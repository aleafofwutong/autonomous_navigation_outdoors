# FAST-LIO Terrain Navigation C++

This package contains high-throughput data-plane nodes used with the Python
`fastlio_terrain_navigation` package. The Python package keeps exploration,
launch orchestration, simulation, and operator-facing logic; this package
handles large, high-rate sensor buffers.

The `sensor_gateway` node:

- crops and voxel-downsamples both lidar clouds before remote transport;
- rate-limits lidar, IMU, and already-compressed JPEG streams;
- reconstructs the rear lidar Unix epoch from the PPS-disciplined sensor
  clock and the synchronized NX host clock after every boot;
- applies the same offset to the cloud header, every `float64 timestamp`
  point field, and the rear lidar IMU;
- publishes only `/remote/*` topics, leaving raw navigation topics unchanged.
- relays both camera calibration messages so projected lidar/image fusion uses
  the actual intrinsics rather than a guessed field of view.

The navigation data plane also provides:

- `semantic_cloud_register`: timestamp-aligns 6DoF odometry, transforms only
  XYZ, and retains the original organized layout plus `intensity`, `ring` and
  per-point `timestamp` bytes;
- `ribbon_lidar_fusion`: projects front-lidar returns into the camera red mask,
  publishes metric ribbon points in the robot base frame, and remains invalid
  until `extrinsics_verified` is explicitly enabled;
- `local_terrain_map`: builds a 6 m rolling elevation/step/slope obstacle map
  at 10 Hz and publishes separate marking and clearing clouds for Nav2.

The Python persistent terrain mapper consumes `/terrain_map/ribbon_mask` and
adds it to the ETH GridMap as `red_boundary`. This semantic layer is lethal in
the navigation cost output but never overwrites the `elevation` layer.

Build and start:

```bash
colcon build --symlink-install \
  --packages-select fastlio_terrain_navigation fastlio_terrain_navigation_cpp \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch fastlio_terrain_navigation_cpp sensor_gateway.launch.py
```

The real-robot preview launch starts all three data-plane nodes while keeping
the exploration and motor command gates disabled:

```bash
ros2 launch fastlio_terrain_navigation orin_exploration_preview.launch.py \
  exploration:=false ribbon_lidar_extrinsics_verified:=false
```

After measuring and writing the lidar-to-camera optical transform in
`config/terrain_perception.yaml`, set
`ribbon_lidar_extrinsics_verified:=true`. Do not enable that flag for identity
placeholders: a wrong optical transform would place the red boundary in the
wrong 2.5D cells.

Status is published on `/remote/sensor_gateway/status`. Rear data is held while
the epoch estimator collects its initial samples or after a detected clock
rollback. The node does not publish motion commands.
