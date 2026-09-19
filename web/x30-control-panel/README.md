# X30 control panel

This React + Vite frontend provides posture selection, linear/angular velocity
targets, a press-and-hold deadman control, and an interface-level emergency
stop. It starts in demo mode and does not connect to the robot automatically.

```bash
npm install
npm run dev
```

## WebSocket protocol

Remote mode expects a safety gateway. Outbound JSON messages use protocol
`x30-control.v1`:

- `session.hello`
- `posture.command` with `posture=stand|crouch|crawl`
- `velocity.command` with `linear_mps`, `angular_radps`, and `deadman=true`
- `velocity.stop` with a stop `reason`
- `emergency.stop` with `latched=true|false`

The gateway may send `robot.state` with a matching `posture`, or
`session.error` with a human-readable `message`. The frontend is not a safety
controller: the gateway must enforce authentication, ownership, limits,
watchdogs, obstacle stops, and physical emergency-stop behavior.

## Gazebo simulation

Build the simulation packages, then run the local-only Gazebo gateway in an
isolated ROS domain:

```bash
cd /home/aleafofwutong/nav/ATEC-mapping_navigation
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  sentry_quadruped_control sentry_simulation sentry_gazebo
source install/setup.bash
ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 ros2 launch sentry_gazebo \
  web_control_sim.launch.py gazebo_gui:=true websocket_port:=8766
```

In the control panel, select `WebSocket`, enter
`ws://127.0.0.1:8766/control`, and press `连接`. The gateway is bound to the
loopback interface, clamps velocity, applies a 350 ms command watchdog, and
locks motion while emergency stop or a non-standing posture is active.
