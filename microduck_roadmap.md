# Microduck ROS 2 roadmap

The repository roadmap is the working checklist. Checked items state the level of verification completed. See the [package guide](README.md) and [robot command inventory](COMMANDS.md).

Current priority is reliable navigation in the external MuJoCo simulator through the real Microduck daemons. Preserve the robot's motion limits, walking floor, start kick, and stop-walking/keep-turning obstacle behavior. AprilTag localization is low priority. Physical validation resumes when a robot is available.

## Implemented and exercised

- [x] Bridge available robot telemetry, camera, audio, joints, IMUs, ToF, odometry, localization, maps, and status over WebRTC. Keep data publishers through gaps and retire them on disconnect. Discover compatible command publishers lazily.
- [x] Publish the local robot description and measured TF chain. Carry camera distortion and keep sensor timestamps aligned through clock drift and system clock steps. Distortion and clock behavior have ROS node tests.
- [x] Provide observe, teleop, and navigation profiles, a motion gate, and Steam Deck mapping through `joy_teleop`. Verify arming, command expiry, fault disarming, accepted commands, and robot refusals with local WebRTC checks.
- [x] Provide Nav2 goal and waypoint interfaces, plus saved places and routes with map labels. Verify action dispatch and localization checks with synthetic data and mock action servers.
- [x] Provide readiness checks, motion diagnostics, rosbag2 recording, and telemetry-only replay in a separate ROS domain. Verify command topics are excluded from playback.
- [x] Provide a standalone macOS pixi environment, GStreamer wheel loading, and Lyrical CI on Linux and macOS. Run the offline smoke checks in macOS CI.
- [x] Connect to the external MuJoCo simulator through real `robotd`, `tofd`, and `mediad`. Verify camera, ToF, IMU, joints, odometry, TF, velocity delivery, and timeout-to-zero.
- [x] Exercise Nav2 with the real simulator and `mapd`. One short goal succeeded in an earlier run. After adopting the robot's motion values, five short goals failed with progress or collision errors. Reliable navigation remains open below.
- [x] Count turning as progress with Nav2's `PoseProgressChecker`. The local `progress` [smoke check](README.md#smoke-checks-without-a-robot) verified a nine-second turn followed by walking and a stationary timeout using synthetic WebRTC telemetry and real Nav2.
- [x] Verify a [first plan in external MuJoCo](microduck_navigation/README.md#first-plan-in-external-mujoco). Two fresh apartment runs produced plans to a goal 35 cm left of the duck after mapping. Motion execution remains open.

## Next simulation work, in order

- [x] Add a [goal runner](microduck_navigation/README.md#goal-runs-in-external-mujoco) for the external simulator. It keeps parameters, results, timelines, costmaps and ToF points for each goal.
- [x] Diagnose the goal failures. "Collision ahead" was a real object beside the goal. "Failed to make progress" comes from a [dead zone of the walking policy](microduck_navigation/README.md#goal-runs-in-external-mujoco): from a stand it often does not start a turn at the robot's 0.9 rad/s. One of six goals succeeded.
- [ ] Get reliable turns without changing the robot's speeds. Options: retrain the policy upstream, or turn while walking slowly (the robot's autonomy does this near a wall behind it). Measure turning from a stand on a real duck first when one is available.
- [ ] Verify clear-path travel, blocked forward travel, and turning at an obstacle after turns are reliable.
- [ ] Add deliberate Steam Deck takeover during navigation. Cancel the Nav2 goal and switch velocity ownership to teleop. Exercise simultaneous inputs, stale Joy, release-to-stop, and the requirement for a new goal to resume navigation.
- [x] Review a recorded simulator session in RViz. Confirm the robot model, camera, map, and static TF render correctly during isolated replay. A replayed simulator session passed a data check (all 17 links, map, camera, ToF, no command topics). The visual check found wrong mesh colours; the meshes now carry the colours of the real Cream duck and passed the check.

## Further work testable in simulation

- [ ] Add map export and loading through `map_server`, including the Duck Deck map zip, plus an RViz workflow for recording places and reviewing routes.
- [ ] Add compressed camera transport and an upright display option with matching intrinsics and frame semantics.
- [ ] Expose volume, autonomy, soccer, theremin, and other robot commands for concrete workflows. Preserve robot refusals and define execution feedback and cancellation before adding skill actions.
- [ ] Add a host camera perception demo using a ball, publishing timestamped `vision_msgs/Detection2DArray`. Validate against replay before connecting detections to gaze.
- [ ] Add an offline text interface for named destinations, gaze, and skills. Evaluate push-to-talk after those deterministic commands have documented outcomes.
- [ ] Investigate owner-authenticated rendezvous for remote bridge sessions using Microduck's remote access design. Verify media, telemetry, and command routing.
- [ ] Evaluate multi-duck launch profiles using the external simulator, with ROS namespaces and distinct TF frame names.

## Low priority

- [ ] Revisit AprilTag-assisted localization and its ROS integration after the simulation navigation work. Camera delay, moving-head alignment, and board performance measurements depend on hardware access.

## Physical validation when a robot is available

- [ ] Verify Steam Deck axes, buttons, and trigger signs with the intended driver. Exercise D-pad mode changes, held controls, skill availability, and stopping after release or driver loss.
- [ ] Bring up a physical duck in observe mode. Check actual RGB and calibration, fitted IMUs, ToF orientation, battery reporting, map acquisition, and TF alignment during movement.
- [ ] Verify a short teleop drive, release-to-stop, stale commands, disconnect, fall reporting, and rearming. Record and replay the run before tuning.
- [ ] Validate Nav2 goals and waypoint routes. Tune footprint and speeds against measured walking, turning, and stopping. Check head-mounted ToF coverage and behavior on localization loss.
- [ ] Compare contact odometry and timestamps with recorded motion. Evaluate velocity estimation or sensor fusion against those measurements.
