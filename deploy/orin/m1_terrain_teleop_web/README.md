# M1 navigation and safety control

This ROS 2 package serves the Orin dashboard on port `8081`.

The browser displays:

- robot connection, posture, speed, terrain, faults and strategy state;
- 2.5D terrain-map dimensions, coverage and lethal-cell count;
- autonomous frontier-exploration state and completion;
- software and hardware emergency-stop state.
- a target switch and a manual, bounded 3D point-cloud snapshot (raw or filtered).

## Local Gazebo dashboard

With Gazebo Classic and ROS 2 Humble installed, from the repository root:

```bash
source /opt/ros/humble/setup.bash
source scripts/setup_grid_map_overlay.bash
colcon build --symlink-install --packages-select \
  fastlio_terrain_navigation m1_terrain_strategy_switcher m1_terrain_teleop_web
source install/setup.bash
ros2 launch m1_terrain_teleop_web gazebo_web_exploration.launch.py \
  python_executable:=/path/to/python-with-fastapi-uvicorn-websockets \
  gui:=false rviz:=false
```

Open `http://127.0.0.1:8082/`. The launch forces `ROS_DOMAIN_ID=92`,
`ROS_LOCALHOST_ONLY=1` and Fast DDS for its child processes; the robot stack
uses a separate ROS domain and stays untouched. The simulation page binds only
to loopback and starts with exploration disabled and the SI velocity gate off.
Click **开始自主探索** to enable the explorer then the Gazebo command gate.
Click **停止导航 / 手动建图** to close the gate, cancel goals, then disable the
explorer. Estop latches the simulation gate until the simulation is restarted.
The real-robot link navigates to the configured Orin page; switching targets
never forwards commands across the two servers.

Click **获取单帧** to request one registered raw or filtered/downsampled
`PointCloud2` frame. The browser receives no point cloud while idle and each
response contains at most 6,000 XYZ points. A stale cloud fails with HTTP 503.

It also provides guarded controls for autonomous frontier navigation and
operator-supplied point-to-point Nav2 goals. It does not expose manual
velocity, posture, scale, emergency-stop recovery, or unrestricted ROS command
controls.

Starting autonomous navigation performs this ordered sequence:

```text
take SDK control -> enable frontier explorer -> ARM terrain strategy
-> enable Nav2 command gate
```

Starting point-to-point mode uses the same guarded sequence but explicitly
disables the frontier explorer. It then waits at zero command for a goal on
`/navigate_to_pose`.

Nav2 publishes SI velocities to `/navigation/dry_run/cmd_vel`. The command gate
limits and normalizes them before publishing `/terrain_strategy/cmd_move_norm`,
which remains the strategy switcher's sole upstream motion input. The gate is
disabled at process start and publishes zero when disabled or input is stale.

Stopping either mode uses this order:

```text
disable command gate -> cancel all NavigateToPose goals -> disable explorer
-> DISARM -> release SDK control
```

The emergency-stop write remains one-way:

```text
/robot_gateway/safety/soft_estop_cmd  std_msgs/Bool(data=true)
```

Triggering it also stops navigation and requests `/terrain_strategy/arm=false`.
Recovery must use the onsite safety procedure.

## WebSocket protocol

`/ws/status` pushes status snapshots. Clients may send only:

```json
{"type":"heartbeat"}
{"type":"set_navigation","enabled":true,"mode":"exploration"}
{"type":"set_navigation","enabled":true,"mode":"point_to_point"}
{"type":"set_navigation","enabled":false}
{"type":"emergency_stop","latched":true}
```

All direct keyboard, velocity, scale, arm and recovery messages are rejected.

## Test

```bash
PYTHONPATH=. pytest -q test/test_monitor.py
node test/test_frontend.js
```
