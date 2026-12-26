# microduck_bridge

Translates the robot's WebRTC telemetry and media into ROS 2 topics, and forwards ROS commands when enabled.

## Run

```sh
ros2 launch microduck_bridge bridge.launch.py signaller:=ws://<robot-ip>:8443
```

Use `robot_description:=false` if another launch already runs `robot_state_publisher` with the Microduck URDF. Set `motion_commands:=true` to accept commands, and `peer_id:=...` for a signalling server with multiple producers. The bridge reconnects and resubscribes when its session drops. It needs a directly reachable GStreamer signalling endpoint; Microduck account rendezvous login is outside this connection flow.

## Topics

| Topic | ROS 2 type | Source |
| --- | --- | --- |
| `joint_states` | `sensor_msgs/JointState` | Measured positions and velocities in radians and radians/s. The wire joint `mouth` appears as URDF joint `jaw`. |
| `joint_telemetry` | `microduck_bridge/JointTelemetry` | Joint targets, current magnitude in amperes and servo impact-guard state. |
| `imu/data` | `sensor_msgs/Imu` | Trunk orientation and angular velocity. Acceleration is marked unavailable. |
| `head_imu/data`, `head_imu/temperature` | `sensor_msgs/Imu`, `sensor_msgs/Temperature` | Head orientation, angular velocity, acceleration and chip temperature when fitted. |
| `tof/points` | `sensor_msgs/PointCloud2` | Organized XYZ cloud in metres using robot-provided beam geometry, with NaN for unusable returns. |
| `tof/range_raw`, `tof/status` | `sensor_msgs/Image` | Raw radial ranges in metres as `32FC1` and parallel sensor status codes as `mono8`. Use the status image to interpret invalid returns. |
| `camera/image_raw`, `camera/camera_info` | `sensor_msgs/Image`, `sensor_msgs/CameraInfo` | Decoded RGB8 and same-stamp intrinsics for the streamed pixel orientation. `CameraInfo` appears when the robot supplies matching intrinsics, with `plumb_bob` distortion (all zeros when the robot has no lens model). |
| `audio` | `microduck_bridge/AudioFrame` | Received microphone PCM when the robot offers an audio track. |
| `odom` | `nav_msgs/Odometry` | Contact odometry for `base_link` with trunk gyro angular velocity when present. Linear velocity is unavailable. |
| `localization/pose`, `map` | `geometry_msgs/PoseStamped`, `nav_msgs/OccupancyGrid` | Localized planar trunk pose and occupancy grid from mapd, when available. `map` uses transient-local durability. |
| `battery_state`, `temperature/cpu`, `temperature/motor_max` | `sensor_msgs/BatteryState`, `sensor_msgs/Temperature` | Motor-bus voltage, 0–1 battery percentage and reported temperatures. |
| `control/state` | `diagnostic_msgs/DiagnosticArray` | Selected source, arm state, velocity forwarding state, and the most recent rejection or stop reason. |
| `motion/requested`, `motion/applied` | `geometry_msgs/TwistStamped` | Requested and safety-limited planar velocity intents in `trunk_base`. |
| `robot/gravity` | `geometry_msgs/Vector3Stamped` | Estimated gravity vector in `trunk_base`, in m/s². |
| `robot/link_poses`, `map/keyframes` | `geometry_msgs/PoseArray` | Measured link poses in the robot model's skeleton order and mapping stops in the map frame. |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | Connection, health, unavailable subsystems, localization transitions and request errors. |
| `robot/control_status`, `robot/safety_status` | `diagnostic_msgs/DiagnosticArray` | Policy, loop timing, head command, motion limit reasons, safety flags and gain. |
| `robot/hearing`, `robot/behavior_status` | `diagnostic_msgs/DiagnosticArray` | Onboard petting level, sound and voice counters, autonomy, and active behavior details. |
| `robot/model_info`, `robot/mode_status`, `robot/policy_status` | `diagnostic_msgs/DiagnosticArray` | Wire model geometry and skeleton names, drive mode and policies announced at subscription. |
| `robot/gaze_status` | `diagnostic_msgs/DiagnosticArray` | The gaze solution returned by the robot and whether it was clamped. |
| `camera/stream_status`, `tof/device_status`, `head_imu/device_status` | `diagnostic_msgs/DiagnosticArray` | Camera geometry and calibration metadata, sensor type, frame rates and availability. |
| `localization/state`, `localization/status` | `diagnostic_msgs/DiagnosticArray` | Live localized/lost state and polled mapper statistics and availability. |
| `system/api_status`, `system/info`, `system/usage_telemetry` | `diagnostic_msgs/DiagnosticArray` | API/build version, robot identity and uptime, and anonymous usage reporting state. |
| `system/update_status`, `system/update_progress` | `diagnostic_msgs/DiagnosticArray` | Installed component status and progress by component, including phase, percentage where available and detail. |

High-rate sensors and per-tick status use best-effort sensor QoS. Low-rate status topics offer transient-local durability. Diagnostic fields use individual keys such as `loop.hz` and `limited_by[0]`. For example, `ros2 topic hz /camera/image_raw` checks the image stream, and `ros2 topic echo /robot/safety_status --qos-reliability best_effort` displays the safety flags.

The bridge advertises data topics on the first corresponding sample. A topic stays advertised through a gap in its data, so a subscriber does not miss the first messages when data returns. Data topics disappear when the session disconnects. The map and status snapshots are retained for late subscribers during the session. `/diagnostics` can report a missing sensor or a disconnected robot even when that sensor's data topic is absent.

With motion enabled, the bridge checks ROS discovery four times a second and subscribes only when a publisher advertises the matching topic and message type. Command input is volatile. For a one-shot command, keep the publisher alive until the subscriber matches. Service endpoints follow the robot's command interface independently of topic discovery.

See the [command inventory](../COMMANDS.md) for the robot's wire API and ROS interface mappings. Commands use the same WebRTC session as telemetry.

## Command interfaces

These subscriptions and services are enabled by `motion_commands:=true` on the standalone bridge or by the teleop and navigation bringup profiles. Stamped commands use a current stamp and the `trunk_base` frame.

| ROS interface | Existing ROS type | Microduck command |
| --- | --- | --- |
| `cmd_vel` | `geometry_msgs/msg/TwistStamped` | `robot.move`, using forward, left, and yaw rate. Bringup remaps this input to `control/cmd_vel`. |
| `control/joint_targets` | `trajectory_msgs/msg/JointTrajectory` | One immediate position point addressed to the four neck/head joints or to `jaw`. The bridge converts a jaw angle from −5° to 30° to the robot's opening fraction. |
| `control/look_at` | `geometry_msgs/msg/PointStamped` | `robot.look`, with the point in metres from the trunk origin. |
| `control/body_offset` | `geometry_msgs/msg/PoseStamped` | `robot.pose`, with Z, roll, and pitch offsets. A zero translation and identity rotation clear the offset. |
| `robot/enable` | `std_srvs/srv/SetBool` | `robot.enable`, for onboard policy execution. |
| `robot/stop`, `robot/init`, `robot/relax`, `robot/rest`, `robot/shutdown` | `std_srvs/srv/Trigger` | The corresponding one-shot robot calls. |
| `robot/toggle_policy`, `robot/flashlight_toggle`, `robot/chirp` | `std_srvs/srv/Trigger` | Native policy toggle, flashlight toggle, and the chirp sound. |
| `control/wheee` | `std_msgs/msg/Bool` | True sustains the sound and false releases it. The robot also expires the hold if messages stop. |
| `robot/skills/<name>` | `std_srvs/srv/Trigger` | `robot.do` for skills advertised by the robot with ROS-compatible names. |

Discrete services return the robot's acknowledgment. Use `control/stop` to stop and disarm the ROS velocity source. `robot/stop` is a one-shot robot instruction. The ROS motion gate controls velocity only.

The [command inventory](../COMMANDS.md) lists the robot's wire API and the ROS interface mappings.

## Coordinates and time

The bridge uses SI units and right-handed body frames with X forward, Y left and Z up. Camera optical axes are X right, Y down and Z forward. The bridge combines the robot's upright camera pose with the streamed image's mount rotation so its optical TF and intrinsics refer to those same pixels. [REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst)

The bridge publishes `odom → base_link` from contact odometry and `map → odom` from timestamp-matched localization. The URDF supplies `base_link → trunk_base` and the articulated links. The bridge supplies the sensor transforms from the robot's measured forward kinematics where the robot reports those poses. This includes the head IMU transform on models with that mount in the robot's kinematics. `map → odom` stops receiving updates when localization is lost or its source becomes stale. Use the node parameters `publish_odom_tf` and `publish_map_tf` to delegate either edge to another ROS node. [REP-105](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)

Robot monotonic time is anchored to the least delayed robot-state ticks of the last 30 to 60 seconds. The offset moves by at most 1 ms per tick, so it follows clock drift without stamps running backwards. This preserves relative timing across JSON sensors and video frames carrying GStreamer reference timestamps. Absolute stamps include the smallest recent transport delay. Samples without capture metadata, including microphone audio, use receipt time. With ROS simulated time enabled, messages use the current ROS clock. [Microduck WebRTC timing](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/docs/design/remote-webrtc.md#11-everything-on-the-wire-should-carry-the-time-it-happened--built-verified-on-a-robot)

## License

Apache 2.0, see [LICENSE](../LICENSE). Back to the [workspace README](../README.md).
