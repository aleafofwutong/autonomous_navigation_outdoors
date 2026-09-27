# FAST-LIO 2.5D Terrain Navigation

This package is a standalone ROS 2 Humble terrain-navigation pipeline. It only
reuses the X30 URDF macro and meshes from `sentry_description`; it does not run
or import the existing navigation, simulation, mapping, or control packages.

## Data flow

```text
/cloud_registered -> geometry -> voxel -> adaptive outlier -> elevation grid
       FAST-LIO                                      |-> GridMap + costmap -> Nav2
/Odometry -----------> 6DoF pose/TF bridge          |-> RViz terrain layers
Nav2 /plan ----------> terrain path projector ------> /terrain_path_3d
Nav2 /cmd_vel --------> robot gait/controller or the standalone simulator
```

The mapper is persistent but starts completely unknown. Only registered points
inside the sensor's observed range are fused; it has no prior world map.
All configured global planners reject unknown cells, so paths remain inside the
measured traversable region instead of assuming unseen terrain is clear.

## Build and run

```bash
cd /home/aleafofwutong/nav/ATEC-mapping_navigation
source /opt/ros/humble/setup.bash
colcon build --symlink-install \
  --packages-select sentry_description fastlio_terrain_navigation
source install/setup.bash
ros2 launch fastlio_terrain_navigation terrain_demo.launch.py
```

The demo publishes local registered point clouds and moves the rendered X30
from Nav2 velocity commands. In RViz, use `Nav2 Goal` to set a reachable target
inside the currently observed region.

### ETH/ANYbotics GridMap overlay

The mapper publishes the same persistent terrain data as a standard
`grid_map_msgs/msg/GridMap` on `/terrain_map/grid_map`. It contains
`elevation`, `slope`, `roughness`, `step`, `overhang`, `cliff`, and normalized
`traversability` layers. Unknown cells remain NaN and `elevation` is the basic
validity layer.

On a host with administrator access, install the upstream ROS binary packages:

```bash
sudo apt-get install ros-humble-grid-map ros-humble-grid-map-rviz-plugin
```

For a user-only installation, this repository provides a reproducible overlay:

```bash
./scripts/install_grid_map_overlay.sh
source /opt/ros/humble/setup.bash
source scripts/setup_grid_map_overlay.bash
source install/setup.bash
```

The generated `third_party/grid_map_overlay` is intentionally not committed.
The supplied RViz layout enables the upstream `grid_map_rviz_plugin/GridMap`
display and renders `elevation` as mesh height with `traversability` as color.
Nav2 continues to consume `/terrain_map/costmap`, so GridMap visualization or
filter experiments cannot interrupt navigation.

For real FAST-LIO topics, run:

```bash
ros2 launch fastlio_terrain_navigation terrain_navigation.launch.py \
  simulation:=false
```

For perception-only deployment on physical hardware, use the dedicated safe
launch instead. It starts only the 6DoF pose bridge and terrain mapper; it does
not start Nav2, autonomous exploration, Gazebo, a controller, a velocity
smoother, or any `/cmd_vel` publisher:

```bash
ros2 launch fastlio_terrain_navigation terrain_mapping_only.launch.py \
  use_sim_time:=false \
  publish_grid_map:=false
```

The mapping-only launch holds the same single-instance lock as the full
navigation pipeline, preventing both from publishing odometry and maps at the
same time. Its default inputs remain `/cloud_registered` and `/Odometry`.

For a physical-computer deployment check, start the complete Nav2 stack with
its velocity output isolated from the robot command topic:

```bash
ros2 launch fastlio_terrain_navigation physical_terrain_navigation.launch.py
```

This starts mapping, Smac/Theta*/NavFn planning, MPPI with DWB fallback, and
the Nav2 lifecycle manager, but disables autonomous exploration and publishes
all controller and recovery velocities only on
`/navigation/dry_run/cmd_vel`. Do not remap `output_cmd_vel_topic` to the robot
command input until the live point cloud, odometry, cost map, and TF tree have
been checked in the deployment environment.

## Red-ribbon road following

`red_boundary_navigation.launch.py` follows a road bounded by two continuous,
4 cm wide red ribbons mounted 1.20 m above the ground. It uses only classical
OpenCV: the two HSV red hue intervals, morphology, probabilistic Hough
segments, and robust left/right fitting. No learned detector or prior road map
is used. Segment pairing is evaluated only on image rows where tape was
actually observed; this avoids swapping elevated tapes after extrapolating
them through the optical horizon.

The controller is fail-closed. It requires both ribbons for three consecutive
frames and stops on a stale image. Calibrated rays intersect the known 1.20 m
tape plane, producing metric left/right boundaries at ground level. Before a
command is published, the controller checks the current and 0.8 s predicted
motion of the full rectangular body, inflated by an 18 cm boundary margin.
It also stops when the 2.5D terrain map ahead is unknown or blocked. Detected
boundaries are published as `/red_boundary/boundary_cloud` for RViz, with
intensity 1 for the left and 2 for the right boundary.

While tracking is valid, `minimum_tracking_speed` sets the lowest nonzero
forward command (default `0.20 m/s`) and `nominal_speed` sets its upper bound.
Safety stops remain exactly zero; configure
`0 <= minimum_tracking_speed <= nominal_speed`.

Detection and dry-run command inspection:

```bash
ros2 launch fastlio_terrain_navigation red_boundary_navigation.launch.py \
  image_topic:=/sentry_env_sense/camera_0/image
```

The default is deliberately non-moving: `motion_enabled:=false`,
`camera_pose_verified:=false`, and output on `/navigation/dry_run/cmd_vel`.
Supply the measured intrinsics on the configured `CameraInfo` topic and replace
`camera_{x,y,height,roll_deg,pitch_down_deg,yaw_deg}` in the parameter file.
After checking the selected camera is forward-facing, both metric boundaries
stay aligned with the real tape, the terrain guard is current, and the physical
emergency stop is staffed, explicitly confirm the extrinsics and name the gait
adapter's velocity input topic:

```bash
ros2 launch fastlio_terrain_navigation red_boundary_navigation.launch.py \
  camera_pose_verified:=true \
  motion_enabled:=true \
  output_cmd_vel_topic:=/REPLACE_WITH_VERIFIED_ROBOT_COMMAND_TOPIC
```

`camera_pose_verified:=true` is an operator assertion, not automatic
calibration. With missing `CameraInfo`, an unverified camera pose, either tape
missing, an implausible metric lane width, insufficient body clearance, or a
predicted boundary crossing, the node publishes zero velocity. Occlusion or a
physically incorrect calibration cannot be made safe by software alone, so the
course must keep both tapes visible and a hardware emergency stop remains
required.

The verified gait adapter must stop on a stale velocity stream (recommended
timeout: no more than 0.5 s). A dead ROS process cannot retract the last UDP or
hardware command after its communication context has already closed.

### Dual-lidar guard and M1 deployment status

The physical ribbon launch caps forward commands at `0.10 m/s` (both nominal
and minimum tracking speeds). Its defaults remain `motion_enabled:=false` and
`/navigation/dry_run/cmd_vel`. With motion explicitly enabled it additionally
requires fresh front and rear `PointCloud2` clouds at their original timestamps,
valid TF into `base_footprint`, a current 2.5D terrain map, calibrated camera
intrinsics/extrinsics, and a live external emergency-stop `Bool` heartbeat
(`false` means armed; `true` latches stop until node restart). Missing data,
an obstacle across all in-bounds steering candidates, or a lost heartbeat
commands zero. The point-cloud check uses the full body rectangle, a 20 cm
obstacle margin and 4 s of prediction. Local avoidance is attempted *inside*
the current observed ribbons; it cannot promise passage through every obstacle
or guarantee a physical stop if the gait controller ignores a zero command.
For the current stop-before-obstacle task, the physical launch also sets
`obstacle_standoff_distance=2.0`: distance is measured from the body's front
to the nearest in-path lidar return, with an additional 0.10 m plus
`speed * (lidar_timeout + command_delay)` reaction allowance (about 0.20 m
at 0.10 m/s). Once reached, the node stays stopped until restarted. These
parameters do not make an uncalibrated sensor measurement reliable.

Read-only M1/Orin checks on 2026-09-16 found real topics
`/front_camera/image` (`camera_front`), `/front_lidar` (`rslidar_head`),
`/rear_lidar` (`rslidar_tail`) and `/odom/current_pose`. There is no live
`CameraInfo` or validated bridge from this package's ROS `/cmd_vel` to the
M1 high-level SDK. The rear cloud timestamp was about `2165 s` while camera,
front cloud and odometry were near `178957161x s`: the two lidar timestamps
are not in one clock domain. The Orin's existing `codex4nav/track_nav_ws`
uses a `0.40 m` ribbon-height assumption; the operator now estimates the
physical tape is approximately `0.80 m`, while this package still assumes
`1.20 m`. The exact measured height and projection have not been validated.
The existing Orin project marks geometry, boundary enforcement and motion
unverified. A paired front lidar/camera sample additionally produced apparent
returns at the body's front edge inconsistent with the camera view; self
returns and extrinsics must be resolved before trusting the 2 m stop point.
The M1 `/cmd_vel` topic already has a publisher named `MEB`; it must not be
treated as a verified, exclusive high-level velocity input. No external
emergency-stop heartbeat has been verified for this package.
Therefore **do not set `motion_enabled:=true` or route the dry-run topic to
`/cmd_vel` on this M1**. Correct rear-cloud time mapping at the source,
publish rectified front images with matched measured `CameraInfo`, verify
camera and lidar TF and full-footprint clearance on recorded real data,
establish a real independent emergency-stop heartbeat and a watchdog-protected
M1 SDK velocity adapter, and prove the terrain map is live before any guarded
onsite movement. The default `/cloud_registered` and `/Odometry` terrain
inputs are *not* the M1 raw lidar/odometry topics.

On 2026-09-17, a supervised 5 s `/remote/cmd_vel` pulse at 0.10 m/s followed
by 3 s of zero commands produced 0.0 m measured displacement. The subscriber
for `/remote/cmd_vel` subsequently disappeared; `/cmd_vel` has no subscribers.
The front `/laser_scan` is in `base_link`: side-wall returns are outside the
straight body corridor, while repeatable returns around (0.47, 0.05) m appear
near the robot front. The corrected supervised probe in
`scripts/m1_bounded_motion_probe.py` checks a rectangular forward corridor.
Using the vendor SDK **read-only** at `192.168.168.168:8082` showed control
source APP, machine state Remote, motion state Walk, and both E-stops released.
The SDK documentation says it cannot take control from the APP. Do not spoof
the gateway's `/remote/move` publisher or assume another velocity topic is a
safe substitute. The operator must release APP control before an SDK motion
adapter can be validated; `scripts/m1_sdk_status_probe.cpp` reports ownership
without calling `TakeControl` or `Move`.

Useful inspection topics are `/red_boundary/annotated_image`,
`/red_boundary/debug_image`, `/red_boundary/mask`, `/red_boundary/status`,
`/red_boundary/tracking_valid`, and `/red_boundary/boundary_cloud`. The two
annotated-image aliases preserve the source camera header and show the red
segmentation, white tape-pixel edges, yellow/cyan left/right tracks, green
metric center path, magenta short command rollout, and frame-local velocity
command. Centerline damping is display-only: control and all swept-footprint
checks always use the unsmoothed current-frame boundaries, while invalid
perception still stops immediately.
For example:

```bash
ros2 run rqt_image_view rqt_image_view /red_boundary/annotated_image
```

### Ribbon-constrained terrain navigation

`ribbon_terrain_navigation.launch.py` integrates the ribbon perception with
the existing Smac/MPPI terrain navigation instead of running two competing
velocity controllers. Valid metric ribbon observations are transformed into
the map frame and rasterized onto `/terrain_map/ribbon_costmap`; the Nav2 local
and global costmaps consume that fused map. Nav2's smoothed command is then
sent to the red-boundary node in `nav2_guard` mode. The guard caps forward
speed at `0.10 m/s` and publishes zero when the current command would move the
inflated body outside the observed corridor, the camera or Nav2 command is
stale, a required transform is missing, the terrain is unsafe, or the front
point cloud reaches the configured 2 m standoff. Reverse motion is rejected
because a head camera cannot prove the rear body remains inside the ribbons.

The combined launch remains fail-closed by default:

```bash
ros2 launch fastlio_terrain_navigation ribbon_terrain_navigation.launch.py \
  input_cloud_topic:=/cloud_registered \
  input_odometry_topic:=/Odometry \
  image_topic:=/front_camera/image \
  camera_info_topic:=/front_camera/camera_info \
  front_lidar_topic:=/front_lidar
```

This publishes only to `/navigation/dry_run/cmd_vel` with
`motion_enabled:=false` and `camera_pose_verified:=false`. Before enabling
motion, provide measured camera extrinsics through the launch arguments,
publish a matching `CameraInfo`, validate front-lidar TF into
`base_footprint`, and keep a live `/red_boundary/emergency_stop` heartbeat.
The launch produces ROS `Twist` output; a separate watchdog-protected vendor
SDK adapter is still required on the physical M1.

After validating the sensor overlays while stationary, autonomous frontier
goals can be enabled with `exploration:=true`. It is deliberately disabled by
default, and every exploration command still passes through the same ribbon,
terrain, lidar, and emergency-stop guard before reaching the output topic.

### Red-ribbon Gazebo test

The dedicated Gazebo course has two 4 cm red tapes at 1.20 m, support posts,
a forward 640 x 480, 120 degree wide-angle camera, and a terrain-following
kinematic motion bridge.
The route contains a straight, a radius-4 m 90 degree turn, another straight,
a 14 degree ramp that climbs 1 m, and an upper platform. The robot starts 30 cm
left of the road center so the first run also exercises closed-loop centering:

```bash
ros2 launch fastlio_terrain_navigation gazebo_red_boundary_demo.launch.py
```

The simulation supplies its measured 2 m boundary spacing through
`expected_lane_width`; this lets the monocular projection recover depth when
the tapes rise with the ramp. The hardware default is zero (disabled) and must
not be enabled without measuring a genuinely fixed-width course.

This launch is isolated on `/red_boundary/sim_cmd_vel`; it cannot command the
physical robot. Use `gui:=false` for a headless test or
`motion_enabled:=false` to inspect perception with a stationary model. To test
fail-closed behavior while it is moving, remove one tape model:

```bash
ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity \
  "{name: right_red_boundary}"
```

`/red_boundary/status` must change to `metric_boundaries_invalid`, and the next
published simulation velocity must be zero.

Expected inputs are:

| Topic | Type | Meaning |
| --- | --- | --- |
| `/cloud_registered` | `sensor_msgs/msg/PointCloud2` | map-aligned XYZ cloud |
| `/Odometry` | `nav_msgs/msg/Odometry` | full 6DoF root pose |

Set `fastlio_pose_bridge.pose_offset_z` if the input position is a sensor or
body-center pose rather than the `base_footprint` root. The bridge preserves z,
roll and pitch in `/terrain/odometry_3d`, `/odom`, and TF. Nav2 consumes the
planar velocity subset (`linear.x`, `angular.z`); gait and attitude control stay
below this package.

Set `terrain_mapper.sensor_offset_{x,y,z}` to the lidar origin relative to the
odometry root, expressed in the robot body frame. The X30 simulation default is
`[0.0, 0.0, 0.826]` m. Correct offsets keep tilted body and leg returns out of
the persistent overhang layer while range limits remain centered on the lidar.

## RViz outputs

The supplied RViz layout contains switchable displays for:

| Stage or layer | Topic |
| --- | --- |
| FAST-LIO registered input | `/terrain_map/raw_cloud` |
| Geometry-filtered cloud | `/terrain_map/filtered_cloud` |
| Voxel-downsampled cloud | `/terrain_map/voxel_cloud` |
| Adaptive-radius outlier-filtered cloud | `/terrain_map/denoised_cloud` |
| Final cloud compatibility alias | `/terrain_map/downsampled_cloud` |
| Height-colored surface | `/terrain_map/elevation` |
| Slope in degrees | `/terrain_map/slope` |
| Roughness in meters | `/terrain_map/roughness` |
| Local step height in meters | `/terrain_map/step` |
| Overhang detections | `/terrain_map/overhang` |
| Cliff/negative-obstacle detections | `/terrain_map/cliff` |
| Traversability cost | `/terrain_map/costmap` |
| ETH/ANYbotics multi-layer GridMap | `/terrain_map/grid_map` |
| Nav2 planar path | `/plan` |
| Terrain z/roll/pitch projected path | `/terrain_path_3d` |
| MPPI candidate trajectories | `/trajectories` |
| Safe frontier staging cells | `/terrain_explorer/frontiers` |

Slope, roughness and step use the point cloud `intensity` channel for color,
while every point remains at its measured 3D elevation.

## Terrain limits

The defaults are conservative starting values for the simulated X30, not a
substitute for vehicle validation:

| Parameter | Default | Typical range | Hard reference range |
| --- | ---: | ---: | ---: |
| `max_slope_deg` | 35 deg | 20-35 deg | 1-45 deg |
| `max_step_height` | 0.35 m | 0.15-0.35 m | 0.01-0.45 m |
| `max_roughness` | 0.08 m | 0.04-0.10 m | 0.005-0.20 m |
| `overhang_min_span` | 0.45 m | 0.35-0.65 m | 0.10-1.00 m |
| `overhang_evidence_threshold` | 4 | 3-8 | 1-60 |
| `overhang_evidence_max` | 60 | 30-120 | 4-255 |
| `voxel_leaf_size` | 0.08 m | 0.05-0.12 m | 0.02-0.25 m |
| `outlier_min_neighbors` | 2 | 1-3 | 0-8 |
| `outlier_base_radius` | 0.10 m | 0.08-0.15 m | 0.02-0.50 m |
| `outlier_range_ratio` | 0.015 | 0.010-0.025 | 0.0-0.10 |
| `resolution` | 0.10 m | 0.05-0.10 m | 0.03-0.20 m |

The first four limits can be updated live. The mapper validates them and
immediately recomputes all terrain costs:

```bash
ros2 param set /terrain_mapper max_slope_deg 32.0
ros2 param set /terrain_mapper max_step_height 0.30
```

Map geometry and voxel resolution are startup-only parameters because changing
them requires rebuilding the persistent grid.

## Planner selection

Default: `Smac2D` globally and `FollowPath` (MPPI) locally.

```bash
# Select another global planner for the next replan.
ros2 topic pub --once /planner_selector std_msgs/msg/String "{data: ThetaStar}"
ros2 topic pub --once /planner_selector std_msgs/msg/String "{data: NavFn}"

# Select DWB, or switch back to MPPI.
ros2 topic pub --once /controller_selector std_msgs/msg/String "{data: DWB}"
ros2 topic pub --once /controller_selector std_msgs/msg/String "{data: FollowPath}"
```

The `NavigateToPose` behavior tree follows the stable-path strategy used by
[GENISOM RoamerX Open](https://github.com/zsibot/genisom_roamerx_open) and the
upstream Nav2 consistent-replanning tree. It computes an initial path
immediately, replans immediately when the goal changes, and otherwise refreshes
the global path every 30 seconds. Both planning triggers write to a candidate
path first and copy it unchanged to the active path only after planning
succeeds. Humble's `IsPathValid` checks the complete polygon footprint,
while SmacPlanner2D generates a center-cell path; using both caused a safe ramp
path to be rejected and resent at 2 Hz. It is intentionally omitted here.
MPPI and DWB still collision-check the full footprint on every control cycle,
and the periodic global refresh routes around newly mapped obstacles. This
avoids replacing a reachable tolerance endpoint during the final turn and
resetting MPPI with an equivalent path every second. Replans are first written
to a candidate path, so a failed plan cannot erase the path currently being
followed. Turning in place counts as progress, but small sampled angular
dithering does not, and the MPPI
horizon covers three seconds so a descent followed by a corner is sampled as
one maneuver. MPPI's velocity-deadband critic rejects commands too small for
the velocity smoother or a quadruped gait controller to execute. Final-yaw
optimization starts only inside the XY goal tolerance so the differential
drive model cannot strand an uncorrectable lateral error at a sharp final
turn. If the selected controller fails, the local costmap is cleared and that
controller is retried once before DWB gets the remaining path. DWB's symmetric
angular samples include zero so path-heading convergence cannot oscillate
indefinitely between the two nearest nonzero samples. A new goal interrupts
the current action.

RoamerX's `1.5 m/s` speed limit, narrow footprint, and 2D laser-only costmap
are intentionally not copied: this package keeps the measured-terrain layers,
the conservative X30 velocity limits, and the X30 collision envelope.
For plugin parameter changes that Nav2 reports as startup-only, cancel the
current goal, update `config/nav2_params.yaml`, and restart the Nav2 stack.
TEB is intentionally not configured because it is not installed in the target
ROS 2 Humble environment.

Enable the independent exploration node in the demo (it is enabled by default):

```bash
ros2 launch fastlio_terrain_navigation terrain_demo.launch.py exploration:=true
```

It sends ordinary `NavigateToPose` goals to the same Nav2 action as RViz. The
goal is always selected from known, non-lethal cells and is at least
`frontier_clearance_m` (default 1.20 m) from the unknown boundary; an unseen
map edge is never treated as a traversable target. Candidate reachability and
the Surface3D planner both erode hard edges by 0.55 m. Surface3D additionally
penalizes the 1.20 m band inside cliffs, obstacles and unknown terrain, so a
narrow bridge or raised route converges on its medial axis instead of merely
skimming the collision inflation radius. Current heading, reverse motion and
edge clearance are ranking costs; they do not make unknown terrain traversable.
An active frontier must fail five consecutive safety checks before it is
canceled, preventing a single changing lidar cell from interrupting progress.
Bootstrap rotation is still footprint collision-checked by Nav2, but is not
mistaken for a frontier staging goal by that extra check.

The explorer repeatedly moves to reachable staging cells with the highest
nearby unknown-area gain. Visited goals and the actually driven corridor remain
excluded, preventing repeated passes along an already mapped boundary. Failed
or stagnant sectors use a wider exclusion for 300 seconds by default instead of
being retried during the same mapping pass. A failed goal never contributes to
the completion confirmation counter. Candidate history is applied to one
ranked frontier set, so the distance fields are not rebuilt for each exclusion
class. Watch its latched state with:

```bash
ros2 topic echo /terrain_explorer/status
ros2 topic echo /terrain_explorer/complete
```

`complete: true` means there is currently no unvisited frontier reachable under
the configured footprint and clearance constraints; it is not a percentage of
the physical environment. Unknown cells may remain behind obstacles, outside
the mapped component, or too close to a boundary. Completion is rechecked every
10 seconds, but map-cell-count jitter alone does not toggle the state. Only a
new safe reachable frontier resumes exploration.

For bounded demonstration courses, `minimum_completion_route_length_m` can
delay completion until the robot has actually driven the required route. Its
default is zero, so normal open-ended exploration behavior is unchanged.

## Gazebo terrain simulation

Gazebo Classic can run the X30 model with a simulated 32-line 3D lidar,
six-degree-of-freedom ground-truth odometry, Nav2 and autonomous exploration:

```bash
ros2 launch fastlio_terrain_navigation gazebo_terrain_demo.launch.py
```

## Segmented forward probing with dual-lidar fusion

`probe_mapping_state_machine` implements a fail-closed segmented strategy:

```text
DISABLED -> PROBING (front lidar clear, 0.10 m/s dry-run command)
         -> STOPPING (10 m travelled, zero command)
         -> FUSING (front + rear cloud registered into map frame)
         -> PROBING (start the next 10 m segment)
```

The node stops immediately when the front cloud is stale, the odometry is
stale, or an obstacle enters `obstacle_stop_m` (default 1.50 m). A rear cloud
whose stamp is not on the Unix/ROS time scale is rejected; the node waits in
`WAIT_REAR_CLOCK` and retries after the rear clock is repaired. The default
output is deliberately isolated from the robot:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch fastlio_terrain_navigation probe_mapping_state_machine.launch.py \
  enabled:=false
```

Enable only the isolated dry-run command after checking the inputs:

```bash
ros2 service call /navigation/probe_mapping/set_enabled \
  std_srvs/srv/SetBool "{data: true}"
```

Fused registered clouds are published on
`/navigation/probe_mapping/fused_cloud`. To feed them into a terrain mapper,
configure that mapper's `input_cloud_topic` to this topic in an isolated test.
Do not remap it to a real robot command topic. Before dual-lidar fusion, both
lidars must either be hardware-synchronised or use the NX host clock; the
current rear-lidar `GPRMC=Absent` state intentionally prevents fusion.

Only one terrain-navigation pipeline may run in a given `ROS_DOMAIN_ID`.
Launch files hold a process lock and reject a second instance before it can
publish another `/odom`, terrain map, TF transform or path. Stop the existing
launch with `Ctrl+C` before restarting it. Boolean launch arguments accept
only `true`, `false`, `1` or `0`; invalid values are rejected before Gazebo or
any navigation nodes start.

Set `gui:=false` for a headless run, `rviz:=false` to disable RViz, or
`exploration:=false` to drive manually through `/cmd_vel`. The finite world
contains a traversable ramp, a 25 cm step, a 42 degree ramp, a wall, an
overhang and a floor opening for cliff detection. By default, a range-limited
ideal terrain sensor supplies the mapper with one internally consistent cloud
surface for deterministic navigation tests; it observes only the current 7 m
neighborhood and never receives the full world in advance. The simulated
32-line Ray lidar is still transformed from `lidar_link` into `map` and
published separately on `/gazebo/registered_points` for sensor and alignment
inspection. Terrain clouds are self-filtered with the nearest buffered 6DoF
odometry sample at the cloud timestamp. Frames without a pose inside
`pose_sync_tolerance_s` are dropped so delayed scans cannot burn moving robot
returns into the persistent overhang and cliff layers. The Gazebo registration
bridge allows a latest-transform fallback only inside a bounded 30 ms window
and stamps the output with the transform actually used. Older scans are
dropped instead of being transformed with an unrelated robot pose. The Gazebo
bridge also removes the X30 body envelope in the lidar frame before TF lookup,
so transform latency cannot move a body return outside the map-frame filter.
The mapper keeps only the newest queued cloud and publishes the large ETH
GridMap message less frequently than the Nav2 costmap to prevent stale sensor
callbacks from accumulating. Pose and cloud callbacks run in separate executor
groups, so expensive map serialization cannot starve the 6DoF pose history at
high simulation rates. Its footprint repair is limited to the padded robot
footprint plus cell-center discretization; the mapper self-filter is kept
inside that repair region so it cannot create a lethal enclosed-unknown ring.
The repair may sample measured ground up to 1.5 m away to bridge the lidar's
near-field ground blind spot, but it still marks only cells under the physical
footprint as known. A bounded `0.4 m` interpolation closes enclosed gaps
between lidar scan bands without expanding the measured map boundary; gaps
whose surrounding height span exceeds the maximum step height stay unknown.
Point fusion and footprint repair share one derived-layer update, and enclosed
unknown regions are found by SciPy's native binary propagation instead of a
Python cell-by-cell flood fill. The ground estimate keeps the lower surface
under genuine overhangs but bounds isolated downward range errors and permits
nearby repeated ground returns to recover immediately; a single noisy return
therefore cannot leave a permanent false step across an otherwise flat route.

Set `synthetic_sensor:=false` to feed only the registered Gazebo Ray returns to
the mapper. The bridge uses a multithreaded executor so TF callbacks can supply
the requested cloud-time transform while the point-cloud callback waits. The
two sources are never fused into the same terrain map: mixing ideal samples
with noisy Ray returns can alternate two slightly different ramp surfaces in
adjacent cells and create transient false slopes. The Ray sensor uses a
`-55 degree` lower elevation angle so level-ground returns begin about `0.61 m`
from the sensor. This leaves only a bounded gap to the physical footprint
repair; the mapper does not need to classify a large unobserved disc as safe in
order to bootstrap exploration.

## Tests

Outdoor ribbon navigation has separate calibrated vertical-stereo and
registered-depth entry points:

```bash
ros2 launch fastlio_terrain_navigation \
  orin_ribbon_stereo_navigation.launch.py motion_enabled:=false
ros2 launch fastlio_terrain_navigation \
  orin_ribbon_depth_navigation.launch.py motion_enabled:=false
```

Both remain fail-closed until `extrinsics_verified:=true`; neither external
ranging mode falls back to monocular tape-width ranging. See
`docs/OUTDOOR_RIBBON_STEREO_DEPTH_ZH.md` for calibration, Orbbec topics and
outdoor acceptance checks.

```bash
colcon test --packages-select fastlio_terrain_navigation
colcon test-result --verbose
```
