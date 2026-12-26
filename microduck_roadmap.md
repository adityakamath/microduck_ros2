# Microduck ROS 2 roadmap

This roadmap covers the ROS 2 integration for Microduck. Checked items have been implemented and exercised at the level stated. Hardware checks stay open until run on the relevant device. See the [package and launch guide](README.md) and [robot command inventory](COMMANDS.md).

## Current stack

- [x] Bridge robot data and commands over WebRTC. Expose joints, IMUs, camera and available intrinsics, ToF, audio when offered, odometry, localization, maps, and robot status through ROS interfaces.
- [x] Advertise bridge data topics as samples become available and retire them on disconnect. Attach command subscriptions when compatible publishers are discovered. Exercise endpoint discovery and disconnect cleanup in WebRTC loopback.
- [x] Vendor `microduck_description` locally and publish the robot model and its TF chain from the bridge and `robot_state_publisher`.
- [x] Gate motion by arming state, command freshness, robot safety and, in navigation mode, localization health. Exercise command and stop paths in WebRTC loopback.
- [x] Provide observe, teleop, and navigation profiles with RViz support. Exercise the Steam Deck layout with synthetic `Joy` through `joy_teleop` and an external driver interface.
- [x] Follow single Nav2 goals and ordered waypoint lists using the onboard map, odometry, and ToF cloud. Exercise the waypoint command path, ToF stopping, and the lost-localization gate in WebRTC loopback.
- [x] Publish the camera lens distortion in `CameraInfo`, send every robot command when two share an API method, and keep sensor timestamps aligned through clock drift and system clock steps. Verified with ROS node tests, not with the WebRTC smoke checks or a robot.

## Tools verified without hardware

- [x] Add a readiness check for observe, teleop, and navigation profiles. Report recent telemetry, TF, and navigation prerequisites. Verify a ready session and refusal with missing or unhealthy signals using synthetic ROS publishers.
- [x] Record telemetry with rosbag2, including the latched map and static TF. Replay in a separate ROS domain with simulated time. Verify that playback delivers telemetry and skips command topics even when they are in the source bag.
- [x] Save map-frame places and ordered routes under an operator-supplied map label. Verify persistence, map label mismatch handling, and dispatch through mock Nav2 action servers.
- [x] Publish timestamped diagnostics for the selected velocity source, arming, rejection, and stop reason. Verify that the gate reports forwarding, sends zero on command timeout, and reports disarming on a safety fault.
- [x] Run WebRTC, Steam Deck Joy, and Nav2 checks with the [local smoke runner](README.md#smoke-checks-without-a-robot). Cover H.264 decoding, reconnect, topic lifecycle, command expiry, ToF stopping, localization loss, and service refusals.
- [x] Connect to the [external MuJoCo simulator](microduck_bringup/README.md#connect-to-an-external-mujoco-simulator) through the real Microduck daemons. Verify camera, ToF, IMU, joints, odometry and TF, and send a ROS velocity command followed by zero on timeout.

## Robustness

Testable without hardware.

- [x] Run the WebRTC smoke checks in the pixi environment on macOS. All three scenarios pass with the camera distortion, command, and clock changes. The scenarios do not assert the distortion values or the clock drift, which the unit tests cover.
- [x] Add CI for lint, build and unit tests on ROS 2 Lyrical. Document the supported distribution and installation prerequisites.
- [x] Add the offline smoke checks to CI. They run in the macOS pixi job. The Linux job does not run them, because it installs no `webrtcsink`.
- [ ] Add deliberate Steam Deck takeover during navigation. Cancel the active Nav2 goal and switch velocity ownership to teleop. Test cancellation, simultaneous inputs, stale Joy, release-to-stop, and the requirement for a new goal to resume navigation.
- [x] Run Nav2 against the external simulator through the bridge, with the real `mapd`, `tofd` and `mediad`. One of two short goals succeeded; the other stopped with "collision ahead".
- [x] Use the robot's own motion values: `pad_drive` speed limits, `autod` walking floor, start kick, turn rate and obstacle behaviour (stop walking, keep turning).
- [ ] After that change, turns pass the collision monitor, but five short simulator goals still failed: no progress (the checker counts position only, not turning) and "collision ahead". Decide how to treat the Nav2 checks that the robot does not have.
- [ ] Give the first goal a connected map. The ToF does not see the floor around the duck, so it starts on a small known island and the planner (`allow_unknown: false`) finds no path until the duck has walked.
- [x] Review whether data topics should be retired after a short gap. They are not: a subscriber could miss the first messages when a topic returned. A topic now stays until the session disconnects.
- [ ] Review a recorded session in RViz and confirm the model, camera, map, and static TF render correctly during replay.

## New features

- [ ] Add compressed camera transport and an upright display option, preserving matching intrinsics and frame semantics. Check whether each option helps recorded or remote workflows.
- [ ] Add map export, loading with `map_server` (including the Duck Deck map zip), and an RViz workflow for recording places and reviewing routes. Reuse Nav2 and ROS tools for map saving and goal handling.
- [ ] Expose volume, autonomy, soccer, theremin, and other robot commands when a concrete workflow needs them. Preserve robot refusals. Add skill actions only where execution feedback and cancellation can be defined against observed robot behavior.
- [ ] Add one camera perception demo on the host using a tag or ball, publishing timestamped `vision_msgs/Detection2DArray`. Validate image and optical-frame alignment against replay. Connect detections to gaze when 3D geometry is available and validated.
- [ ] Add an offline text interface for named destinations, gaze, and skills. Evaluate push-to-talk after those deterministic commands have documented outcomes.
- [ ] Investigate owner-authenticated rendezvous for remote bridge sessions under Microduck's remote access design. Verify media, telemetry, and command routing separately.
- [ ] Evaluate multi-duck launch profiles with ROS namespaces and distinct TF frame names when a second duck is available.

## Cleanup

- [x] Put the packages under version control.
- [x] Remove the unused `microduck_description/meshes/test/` (3.6 MB). No URDF, launch, or test file referred to it.
- [x] Make the `../../microduck` links in the README and command inventory work outside the lab checkout.

## Physical validation

- [ ] Verify Steam Deck axes, buttons, and trigger signs with the intended driver. Exercise D-pad mode changes, held controls, skill availability, and stop behavior after release or driver loss.
- [ ] Bring up a physical duck in observe mode. Check actual RGB and calibration, fitted IMUs, ToF orientation, battery reporting, map acquisition, and TF alignment during movement.
- [ ] Verify a short teleop drive and release-to-stop, stale commands, disconnect, fall reporting, and rearming. Record and replay the run before tuning.
- [ ] Validate a controlled Nav2 goal and waypoint route. Tune footprint and speeds against measured walking, turning, and stopping. Check obstacle coverage on the real head-mounted ToF and behavior when localization disappears.
- [ ] Compare contact odometry and timestamps with recorded motion. Evaluate a linear-velocity estimate or sensor fusion if the data supports it and improves Nav2 behavior.
