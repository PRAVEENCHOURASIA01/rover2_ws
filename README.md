# rover2_ws

ROS 2 Jazzy workspace for a 4-wheel differential-drive rover: modular Python control nodes, a Raspberry Pi hardware interface (L298N over GPIO), wheel odometry, Nav2 navigation, and a MAVLink bridge so the rover shows up in a ground control station such as QGroundControl.

## Packages

| Package | What it holds |
|---|---|
| `rover_description` | URDF, RViz configs, `display.launch.py` |
| `rover_control` | Control nodes (below) and the ROS-free `mavlink_codec` helpers with unit tests |
| `rover_bringup` | `sim_bringup`, `hw_bringup` and `nav_bringup` launch files, Nav2 params, map |

## Node graph

```
keyboard_teleop / Nav2 / mavlink_bridge ──/cmd_vel──▶ motion_controller ──/wheel_commands──▶ robot_interface_{sim,hw}
                                                                                                   │ /joint_states
mavlink_bridge ◀──/odom── odometry_node ◀──────────────────────────────────────────────────────────┘
      │ UDP MAVLink
      ▼
 QGroundControl
```

| Node | Role |
|---|---|
| `motion_controller` | `/cmd_vel` → per-wheel rad/s with differential-drive inverse kinematics |
| `robot_interface_sim` | Integrates wheel commands into `/joint_states` |
| `robot_interface_hw` | Drives the motors through GPIO PWM; publishes estimated `/joint_states` |
| `odometry_node` | `/joint_states` → `/odom` and TF `odom → base_footprint` |
| `fake_lidar` | Synthetic 360° `/scan` for testing Nav2 without a sensor |
| `keyboard_teleop` | WASD teleop on `/cmd_vel` |
| `mavlink_bridge` | ROS 2 ↔ MAVLink telemetry and manual control (below) |

## Safety: command watchdog

Both robot interfaces stop the wheels if `/wheel_commands` stop arriving for `cmd_timeout` seconds (default 0.5 s), for example when Nav2, teleop or the GCS link dies. Driving resumes as soon as a new command arrives. Before this, the motors kept running at the last commanded speed.

## MAVLink bridge

`mavlink_bridge` (pymavlink) streams the rover's state to a GCS and accepts joystick control back.

| Direction | Message | Source / effect |
|---|---|---|
| out, 1 Hz | `HEARTBEAT` | `MAV_TYPE_GROUND_ROVER`, armed flag set while the GCS is driving |
| out, `telemetry_rate` | `ATTITUDE` | `/odom` orientation, converted ENU/FLU → NED/FRD |
| out, `telemetry_rate` | `LOCAL_POSITION_NED` | `/odom` pose and twist, converted to NED |
| out, `telemetry_rate` | `VFR_HUD` | ground speed, compass heading, throttle % |
| out, on events | `STATUSTEXT` | GCS link up, failsafe |
| in | `MANUAL_CONTROL` | `/cmd_vel` (x = forward, r = yaw, with deadband) |
| in | GCS `HEARTBEAT` | link monitor; if the GCS was driving and goes silent for `gcs_timeout`, the rover is stopped |

Frame conversions (ENU → NED, FLU → FRD, yaw → compass heading) live in `rover_control/mavlink_codec.py` with no ROS dependency, so they are unit-tested directly.

Parameters: `gcs_url` (default `udpout:127.0.0.1:14550`), `system_id`, `component_id`, `telemetry_rate` (10 Hz), `enable_manual_control`, `max_linear` (0.3 m/s), `max_angular` (1.0 rad/s), `gcs_timeout` (1.5 s).

## Build and run

```bash
pip install pymavlink            # for mavlink_bridge
cd rover2_ws
colcon build --symlink-install
source install/setup.bash
```

Simulation, with telemetry to QGroundControl on the same machine:

```bash
ros2 launch rover_bringup sim_bringup.launch.py use_mavlink:=true
```

Real rover on the Pi, streaming to a laptop running QGroundControl:

```bash
ros2 launch rover_bringup hw_bringup.launch.py use_mavlink:=true gcs_url:=udpout:<laptop-ip>:14550
```

Navigation:

```bash
ros2 launch rover_bringup nav_bringup.launch.py
```

## Tests

The codec and watchdog tests need only pytest:

```bash
cd src/rover_control && python3 -m pytest test
```

or through colcon: `colcon test --packages-select rover_control`.
