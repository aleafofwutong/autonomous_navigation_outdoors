# M1 navigation and safety control

This ROS 2 package serves the Orin dashboard on port `8081`.

The browser displays:

- robot connection, posture, speed, terrain, faults and strategy state;
- 2.5D terrain-map dimensions, coverage and lethal-cell count;
- autonomous frontier-exploration state and completion;
- software and hardware emergency-stop state.

It also provides guarded start/stop controls for autonomous frontier
navigation. It does not expose manual velocity, posture, scale, emergency-stop
recovery, or unrestricted ROS command controls.

Starting autonomous navigation performs this ordered sequence:

```text
take SDK control -> enable frontier explorer -> ARM terrain strategy
-> enable Nav2 command gate
```

Nav2 publishes SI velocities to `/navigation/dry_run/cmd_vel`. The command gate
limits and normalizes them before publishing `/terrain_strategy/cmd_move_norm`,
which remains the strategy switcher's sole upstream motion input. The gate is
disabled at process start and publishes zero when disabled or input is stale.

Stopping reverses the safety-critical parts in this order:

```text
disable command gate -> cancel frontier goal -> DISARM -> release SDK control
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
{"type":"set_navigation","enabled":true}
{"type":"set_navigation","enabled":false}
{"type":"emergency_stop","latched":true}
```

All direct keyboard, velocity, scale, arm and recovery messages are rejected.

## Test

```bash
PYTHONPATH=. pytest -q test/test_monitor.py
node test/test_frontend.js
```
