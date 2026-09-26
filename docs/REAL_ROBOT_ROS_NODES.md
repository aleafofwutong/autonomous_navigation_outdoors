# M1 real-robot ROS 2 nodes

This document records the ROS 2 interfaces observed on the Orin/M1 on
2026-09-19 and the nodes deployed by this repository. The runtime uses ROS 2
Humble, `ROS_DOMAIN_ID=24`, `rmw_zenoh_cpp`, and the Orin workspace
`/home/nvidia/m1_terrain_calibration_ws`.

For the Chinese operator guide, source locations, and per-node verification
commands, see [REAL_ROBOT_NODE_GUIDE_ZH.md](REAL_ROBOT_NODE_GUIDE_ZH.md).

## Safety state after boot

`m1-autonomy-stack.service` starts mapping, Nav2, the strategy switcher, and
the web dashboard. It deliberately starts in this state:

- `/terrain_explorer/set_enabled = false`;
- `/navigation/command_gate/set_enabled = false`;
- `/terrain_strategy/arm = false`;
- no nonzero autonomous command can reach the robot.

The operator starts or stops autonomy from `http://100.68.24.27:8081/`.
Starting is rejected unless the robot, terrain monitor, 2.5D map, emergency
stops, and required ROS services are healthy. Stopping closes the command gate,
cancels the current Nav2 goal, disarms the strategy, and releases SDK control.

## Sensor publishers on the robot

| Function | Node | Main output | Type and observed format |
| --- | --- | --- | --- |
| Front lidar | `/rslidar_sdk/rslidar_sdk_node` | `/front_lidar` | `sensor_msgs/msg/PointCloud2`; fields `x,y,z,intensity,ring,timestamp` |
| Rear lidar | `/rslidar_sdk/rslidar_sdk_node` | `/rear_lidar` | `sensor_msgs/msg/PointCloud2`; fields `x,y,z,intensity,ring,timestamp` |
| Lidar IMUs | `/rslidar_sdk/rslidar_sdk_node` | `/front_lidar/imu`, `/rear_lidar/imu` | `sensor_msgs/msg/Imu` |
| Front camera transport | `/robot_camera` | `/front_camera/image_compressed` | `sensor_msgs/msg/CompressedImage`, JPEG |
| Rear camera transport | `/robot_camera` | `/rear_camera/image_compressed` | `sensor_msgs/msg/CompressedImage`, JPEG |
| Camera decode | `/image_decode` | `/front_camera/image`, `/rear_camera/image` | `sensor_msgs/msg/Image`, `rgb8` |
| Robot odometry | `/robot_tf` | `/odom/current_pose` | `nav_msgs/msg/Odometry`, frame `odom`, child `base_link` |

Both lidars are present. The terrain mapper currently uses the front lidar;
the rear lidar remains excluded until its source timestamp is verified against
the odometry clock.

## Autonomous navigation nodes

| Node | Responsibility | Important interfaces |
| --- | --- | --- |
| `/front_lidar_static_tf` | Calibrated `base_link -> rslidar_head` transform | TF only |
| `/orin_front_lidar_registration` | Applies lidar extrinsics and the closest 6DoF odometry pose | in `/front_lidar`, `/odom/current_pose`; out `/navigation/front_cloud_registered` |
| `/terrain_mapper` | Persistent 2.5D elevation, slope, roughness, step, overhang, cliff, and cost layers | out `/terrain_map/costmap`, `/terrain_map/*` |
| `/planner_server` | Smac 2D, Theta*, and NavFn global planning | Nav2 planning actions/services |
| `/controller_server` | MPPI local trajectory tracking, with configured DWB fallback | in costmaps/path; out `/cmd_vel_nav` |
| `/velocity_smoother` | Velocity and acceleration limiting | out `/navigation/dry_run/cmd_vel` |
| `/bt_navigator` | Executes `NavigateToPose` behavior trees | action `/navigate_to_pose` |
| `/behavior_server` | Nav2 recovery behaviors | Nav2 behavior actions |
| `/terrain_explorer` | Selects safe, reachable frontier staging goals inside known terrain | service `/terrain_explorer/set_enabled`; status `/terrain_explorer/status` |
| `/terrain_path_projector` | Projects the 2D Nav2 path onto the elevation layer for RViz | 3D path output |
| `/navigation_command_gate` | Fail-closed SI-to-normalized velocity adapter | service `/navigation/command_gate/set_enabled` |

`/terrain_mapper/reset` (`std_srvs/srv/Trigger`) clears the in-memory terrain
grid and immediately publishes an empty latched map. The next registered lidar
cloud begins a new manual mapping session.

The web controller exposes separate `exploration` and `point_to_point` start
modes. Point-to-point mode explicitly disables the frontier explorer before
arming the strategy and opening the command gate. Stopping first closes the
gate, cancels every `/navigate_to_pose` goal, disables the explorer, disarms,
and releases SDK control. With navigation stopped, mapping continues in
manual-mapping mode and no autonomous velocity reaches the robot.

The frontier goal is placed `0.85 m` inside known terrain and additionally
requires `0.50 m` obstacle clearance and `0.45 m` path clearance. Unknown cells
are not traversed.

## Motion-control nodes

The autonomous velocity chain is:

```text
controller_server (MPPI)
  -> /cmd_vel_nav [m/s, rad/s]
  -> velocity_smoother
  -> /navigation/dry_run/cmd_vel [m/s, rad/s]
  -> navigation_command_gate
  -> /terrain_strategy/cmd_move_norm [-1, 1]
  -> terrain_strategy_switcher
  -> Genisom HighLevel SDK Move()
  -> M1
```

`/navigation_command_gate` applies a 0.30 s watchdog and publishes zero while
disabled or stale. Its configured output limits are normalized `0.25` forward,
`0.25` lateral, and `0.35` yaw; conversion references are `0.65 m/s`,
`0.20 m/s`, and `1.20 rad/s`.

`/terrain_strategy_switcher` is the only owner of the SDK `Move()` call. It
also performs terrain-dependent WALK/STAIR posture selection and checks SDK
control ownership, machine state, robot-state freshness, perception freshness,
both emergency stops, and fault state. Relevant services are:

```text
/terrain_strategy/take_control    std_srvs/srv/Trigger
/terrain_strategy/arm             std_srvs/srv/SetBool
/terrain_strategy/release_control std_srvs/srv/Trigger
```

The web node is `/m1_navigation_monitor_web`. It never publishes velocity
directly; it only coordinates these guarded services and can latch software
emergency stop on `/robot_gateway/safety/soft_estop_cmd`.

## Red-ribbon segmentation nodes

The classical-vision node is `/red_boundary_follower`, executable
`red_boundary_follower` from package `fastlio_terrain_navigation`.

Inputs:

```text
/front_camera/image        sensor_msgs/msg/Image
/front_camera/camera_info  sensor_msgs/msg/CameraInfo (required for metric use)
/front_lidar               sensor_msgs/msg/PointCloud2
/terrain_map/costmap       nav_msgs/msg/OccupancyGrid
```

It segments red in the two wrapped OpenCV HSV hue intervals, applies morphology
and geometric line/cluster checks, fits the two road boundaries, and verifies
that the predicted body footprint remains between them. Main outputs are:

```text
/red_boundary/mask             mono8 segmentation mask
/red_boundary/debug_image      segmentation diagnostics
/red_boundary/annotated_image  RGB boundaries and planned path overlay
/red_boundary/boundary_cloud   metric projected boundary points for RViz
/red_boundary/status           reason/status string
/red_boundary/tracking_valid   complete tracking gate
```

`/ribbon_costmap_fuser` converts camera ribbon observations into persistent
lethal costs on `/terrain_map/ribbon_costmap`. The real autonomy stack starts
this fuser in map-only mode; Nav2 and the frontier explorer consume the fused
map, while the visual node's own motion output remains disabled.

The real robot currently publishes no `/front_camera/camera_info`. The map-only
path therefore filters long red tape components and estimates range from the
known 4 cm physical tape width using the configured fallback field of view.
Compact red lamps are rejected by component span and aspect ratio. This is
sufficient for a semantic boundary layer, but it does not remove the stricter
camera-calibration and camera-pose gates used by visual driving. The visual
follower remains fail-closed until those calibrations are measured.

## Deployment ownership

The lidar and camera publishers are part of the robot-body platform runtime.
They are remote ROS 2 peers visible to the Orin over the robot/Orin network;
they are not child processes of `m1-autonomy-stack.service` and their vendor
source is not copied into this repository. Do not start duplicate publishers
on the Orin.

Repository-owned nodes and deployment entry points are:

| Runtime node | Package/executable | Repository source or launcher |
| --- | --- | --- |
| `/orin_front_lidar_registration` | `fastlio_terrain_navigation/bag_lidar_bridge` | `src/fastlio_terrain_navigation/fastlio_terrain_navigation/bag_lidar_bridge.py` |
| `/terrain_mapper` | `fastlio_terrain_navigation/terrain_mapper` | `src/fastlio_terrain_navigation/fastlio_terrain_navigation/terrain_mapper.py` |
| `/terrain_explorer` | `fastlio_terrain_navigation/terrain_explorer` | `src/fastlio_terrain_navigation/fastlio_terrain_navigation/terrain_explorer.py` |
| `/navigation_command_gate` | `fastlio_terrain_navigation/navigation_command_gate` | `src/fastlio_terrain_navigation/fastlio_terrain_navigation/navigation_command_gate.py` |
| `/red_boundary_follower` | `fastlio_terrain_navigation/red_boundary_follower` | `src/fastlio_terrain_navigation/fastlio_terrain_navigation/red_boundary_follower.py` |
| `/ribbon_costmap_fuser` | `fastlio_terrain_navigation/ribbon_costmap_fuser` | `src/fastlio_terrain_navigation/fastlio_terrain_navigation/ribbon_costmap_fuser.py` |
| `/terrain_strategy_switcher` | `m1_terrain_strategy_switcher/strategy_node` | `deploy/orin/m1_terrain_strategy_switcher/` |
| `/m1_navigation_monitor_web` | `m1_terrain_teleop_web` | `deploy/orin/m1_terrain_teleop_web/` |
| complete guarded stack | systemd/launch | `deploy/orin/start_m1_autonomy_stack.sh`, `launch/orin_exploration_preview.launch.py` |

`/terrain_strategy_switcher` is deployed from the tracked source tree above
into the Orin workspace. It is the sole process allowed to forward navigation
velocity to the vendor SDK.

## Verified runtime snapshot

At 2026-09-19 20:55 CST the service was active and enabled with a 4 GiB
`LimitMEMLOCK`. Runtime state was fail-closed:

```text
/navigation/command_gate/enabled = false
/terrain_explorer/status         = disabled
/terrain_strategy/state          = DISARMED, armed=false
```

The terrain map was publishing at 0.10 m resolution with a 400 x 400 grid and
origin `(-20, -20)`. The robot position was approximately `(-14.38, -0.43)`,
inside the map. The three `Robot is out of bounds of the costmap` messages in
the service journal occurred only during initial map startup; they did not
continue after the first valid map.

## Operations

Service state and logs:

```bash
sudo systemctl status m1-autonomy-stack.service
sudo journalctl -u m1-autonomy-stack.service -f
```

Start and stop the deployed stack:

```bash
sudo systemctl start m1-autonomy-stack.service
sudo systemctl stop m1-autonomy-stack.service
```

Read-only checks:

```bash
ros2 node list
ros2 node info /rslidar_sdk/rslidar_sdk_node
ros2 node info /robot_camera
ros2 topic info /terrain_strategy/cmd_move_norm -v
ros2 topic echo /navigation/command_gate/enabled --once
ros2 topic echo /terrain_explorer/status --once
```

Manual emergency stop remains one-way:

```bash
ros2 topic pub --once /robot_gateway/safety/soft_estop_cmd \
  std_msgs/msg/Bool '{data: true}'
```

Do not recover emergency stop remotely. Use the onsite safety procedure.
