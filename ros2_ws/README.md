# UGV A012 — ROS 2 Jazzy / Isaac Sim 5.1

Workspace: `C:\isaacsim\ros2_ws` (`/mnt/c/isaacsim/ros2_ws` in Ubuntu-24.04).

## Isaac Sim

Close Isaac Sim normally after saving your work. Start it with
`C:\isaacsim\ros2_ws\start_isaac_ros.bat` to load the ROS bridge and DDS environment.
The launcher runs `run_ugv.py`, opens
`C:\isaacsim\assets\trees\forest_ugv_ros_fixed.usdc`, selects Overview,
initializes SimulationContext and starts physics automatically.
It advances physics and rendering explicitly. Stop/Play requests a fresh reset.
The launcher disables Vulkan to use the NVIDIA-documented Windows viewport
flickering workaround: https://github.com/isaac-sim/IsaacSim/issues/509
It uses a 24-hour non-looping timeline. An invalidated tensor-view session should be closed and
started fresh, rather than repeatedly pressing Play on stale physics handles.
Inspector issue: https://github.com/isaac-sim/IsaacSim/issues/454
Do not substitute `forest_square_120m.usdc`: that older map has no ROS graph.
Robot articulation: `/World/UGV`. The supplied robot USD is copied into `assets/ugv`.
Water reaches the terrain bank. The launcher applies approximate hydrostatic
buoyancy and quadratic drag using `water_physics.py`, at every physics step.
Forces are distributed over eight cells per UGV rigid body, producing lift,
drag and torques when partially submerged. Land and pond bottom keep collision.
The surface is a visual mesh: this is not a particle-fluid/wave/splash solver.

The supplied UGV has no measured sealed displacement data. The default assumes
an effective density of 1500 kg/m3, so it sinks when fully submerged. This is a
configurable approximation, not a calibrated amphibious vehicle model.
To specify a measured displaced volume for a rigid body, author a positive
double USD attribute `water:displacedVolume` in cubic metres. Otherwise volume
is estimated as body mass divided by effective density for the UGV. Other rigid
bodies with explicit positive mass use their local bounding-box volume as an
approximation. Bodies are registered when the launcher initializes the scene.
Water forces run only through this launcher; opening the USD alone does not
install the Python physics callback.

## Ubuntu terminal

### Keyboard teleoperation

Start both keyboard nodes in one interactive Ubuntu terminal:

```bash
bash /mnt/c/isaacsim/ros2_ws/teleop.bash
```

Pipeline: keyboard -> `/ugv/keyboard` (`std_msgs/msg/String`) ->
`keyboard_controller` -> `/ugv/joint_command` (`sensor_msgs/msg/JointState`).
The existing pipe bridge forwards JointState commands to Isaac.

Hold W/S for straight forward/reverse, A/D for forward left/right,
Z/C for reverse left/right. Space or X stops; +/- changes wheel speed;
Q exits. Commands time out after 0.6 s without key repeats.
Selected speed starts at 0.5 m/s. +/- adjusts it by 0.25 m/s, up to 13 km/h (3.6111 m/s). /ugv/set_speed_mps accepts a Float64 setpoint and /ugv/speed_mps reports the selected magnitude. Steering defaults to 0.35 rad.
Rear steering remains centered. This is simple parallel front steering.

To observe the intermediate topic in another terminal:

```bash
source /mnt/c/isaacsim/ros2_ws/activate.bash
ros2 topic echo /ugv/keyboard std_msgs/msg/String --no-daemon
```

For separate terminals, run `ros2 run forest_ugv_control keyboard_controller`
and `ros2 run forest_ugv_control keyboard`, sourcing activate.bash in both.
Stop any other joint-command publishers before using teleoperation.

```bash
source /mnt/c/isaacsim/ros2_ws/activate.bash
ros2 topic echo /ugv/joint_states sensor_msgs/msg/JointState --no-daemon
```

In another Ubuntu terminal, a small front-left steering command (radians):

```bash
source /mnt/c/isaacsim/ros2_ws/activate.bash
ros2 run forest_ugv_control joint_command --ros-args -p 'names:=[fl_steering]' -p 'values:=[0.2]'
```

Reset steering with `values:=[0.0]`. GPR example:

```bash
ros2 run forest_ugv_control joint_command --ros-args -p 'names:=[gpr_rx_tilt]' -p 'values:=[0.1]'
```

Wheel velocity example (one wheel, rad/s):

```bash
ros2 run forest_ugv_control joint_command --ros-args -p velocity:=true -p 'names:=[fl_wheel_drive]' -p 'values:=[0.5]'
```

Explicit stop: repeat with `values:=[0.0]`. Do not assume stopping a publisher
resets the last wheel command; pause Isaac Sim if the connection is lost.
No node or motion starts automatically.

Topics: `/ugv/joint_command` and `/ugv/joint_states` (`sensor_msgs/msg/JointState`), `/clock`.
Windows uses Fast DDS domain 0. Ubuntu uses Cyclone DDS domain 17, installed
locally. `windows_relay.py` and `wsl_relay.py` carry JointState messages in both
directions over subprocess pipes, avoiding cross-OS DDS networking. The launcher
starts the bridge automatically. Always source `activate.bash` in Ubuntu.
Use `--no-daemon` for `ros2 topic echo/list` to avoid stale ROS CLI discovery.
Bridge counters: `relay_status.json` and `wsl_relay_status.json`.

## Joint modes and limits

| Names | Mode | Limits |
| --- | --- | --- |
| fl_steering, fr_steering, rl_steering, rr_steering | Position | ±pi/2 rad |
| fl_wheel_drive, fr_wheel_drive, rl_wheel_drive, rr_wheel_drive | Velocity | Continuous |
| gpr_rx_tilt, gpr_tx_tilt | Position | ±pi/6 rad |
| gpr_rx_pol, gpr_tx_pol | Position | 0 to pi/2 rad |

Robot drive gains and max forces are preserved from the supplied USD.
ROS commands use radians, while USD angular drive attributes use degrees.

Rebuild:

```bash
source /opt/ros/jazzy/setup.bash
cd /mnt/c/isaacsim/ros2_ws
colcon build --symlink-install --packages-select forest_ugv_control
```

Graph creation helper: `configure_isaac.py` (run once in Isaac Script Editor only
if the scene has no `/World/UGV_ROS` graph). Enable `isaacsim.ros2.bridge` first.

Reference: https://docs.isaacsim.omniverse.nvidia.com/5.1.0/ros2_tutorials/tutorial_ros2_manipulation.html

## Simulated ZED
Restart `start_isaac_ros.bat` to create the runtime camera graph. Merely opening
USD does not start the camera publishers. Resolution: 640x360, one publication
per six simulation frames (10 Hz at 60 simulation frames/s). Images and depth
are rendered by Isaac, not the ZED SDK. Intrinsics are provisional.

Topics: `/zed/left/image_raw`, `/zed/right/image_raw`, `/zed/depth/image_raw`,
`/zed/points`, `/zed/left/camera_info`, `/zed/right/camera_info`.
WSL uses sensor-data best-effort QoS. A dedicated bounded relay transports CDR
messages, preserving timestamps and frame IDs, independently of joint control.
For RViz point clouds set Fixed Frame to `zed_left_optical_frame` and add
PointCloud2 `/zed/points` with Best Effort reliability. This release does not
publish camera-to-world TF. For images add an Image display with Best Effort.

Check in Ubuntu after sourcing activate.bash:
```
ros2 topic list --no-daemon
ros2 topic echo /zed/left/camera_info --once --qos-reliability best_effort
```
Relay logs: `zed_relay.log`; counters: `zed_relay_status.json`.

## First visual SLAM (RTAB-Map, RGB-D)
Installed on Ubuntu-24.04. Restart Isaac using start_isaac_ros.bat after this
update so the ZED WSL relay uses RELIABLE QoS (required for large images).
Then, in Ubuntu:
```
bash /mnt/c/isaacsim/ros2_ws/slam.bash
```
Keep Isaac in Play and drive slowly using teleop in another terminal. Ctrl+C
stops SLAM cleanly and closes its database. Each run creates a separate DB in
`C:/isaacsim/ros2_ws/slam_maps/`; previous maps are never deleted automatically.
Outputs: `/slam/odom`, `/slam/cloud_map`, `/slam/map`, and TF
`map -> odom -> base_link -> zed_left_optical_frame`.
This is RGB-D SLAM with simulated ideal depth; no IMU or wheel odometry is
fused yet. Camera intrinsics are provisional. No simulator world pose is fed
into localization. `/clock` derives from camera-info timestamps. Restart SLAM
after resetting Isaac time. The existing blue Isaac overlay is live sensor
points, not the SLAM map. Map-to-Isaac display alignment is not implemented.
Validation received visual odometry and a nonempty cloud in the `map` frame;
see `slam_validation.json`. Driving accuracy and loop closure remain untested.

