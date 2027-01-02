# Microduck ROS 2

[![ROS 2](https://img.shields.io/badge/ROS_2-Lyrical-blue?logo=ros)](https://docs.ros.org/en/lyrical/)
[![CI](https://github.com/adityakamath/microduck_ros2/actions/workflows/ci.yml/badge.svg)](https://github.com/adityakamath/microduck_ros2/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![Meshes](https://img.shields.io/badge/Meshes-CC_BY--NC--SA_4.0-lightgrey.svg)](microduck_description/meshes/LICENSE.md)
[![Website](https://img.shields.io/badge/Website-kamathrobotics.com-orange)](https://kamathrobotics.com)

ROS 2 packages to observe, drive and navigate [Microduck](https://pollen-robotics.com/microduck/), the small open-source biped by [Pollen Robotics](https://pollen-robotics.com/). The bridge receives RGB video, microphone audio and JSON-RPC telemetry over the robot's WebRTC session, and publishes the articulated TF tree from the measured joint states.

> [!NOTE]
> **ROS 2 Lyrical only** for now. This is an independent project, not an official Pollen Robotics package.

## Safety and warnings

> [!WARNING]
> **The robot walks and can fall or hit things.** `control/stop` and `robot/stop` are software calls, not a hardware emergency stop. They do not help if the software or the network link has failed. Keep the robot within reach and clear of edges.

The stack is tested with unit tests, a local WebRTC fixture and the external MuJoCo simulator. **It is not yet validated on a physical robot.** It is a work in progress with AI-assisted content. Expect breaking changes. No warranty, see [LICENSE](LICENSE).

## How it fits together

```mermaid
flowchart LR
    R["Microduck<br/>(WebRTC, port 8443)"] <--> B["microduck_bridge"]
    B -->|"topics and TF"| V["RViz, rosbag2"]
    B -->|"map, odom, ToF"| N["microduck_navigation<br/>Nav2"]
    D["Steam Deck or keyboard"] --> C["microduck_control<br/>motion gate"]
    N --> C
    C -->|"control/cmd_vel"| B
    U["microduck_description<br/>URDF and meshes"] --> B
```

## Packages

| Package | Purpose |
| --- | --- |
| [`microduck_bringup`](microduck_bringup/README.md) | Launch profiles, RViz, simulator connection, readiness check, record and replay |
| [`microduck_bridge`](microduck_bridge/README.md) | WebRTC to ROS 2: topics, TF, command interfaces |
| [`microduck_control`](microduck_control/README.md) | Velocity gate, arming, Steam Deck and keyboard teleop |
| [`microduck_navigation`](microduck_navigation/README.md) | Nav2, named places and routes |
| [`microduck_description`](microduck_description/README.md) | URDF, xacro and meshes |

See also the [robot command inventory](COMMANDS.md) and the [roadmap](microduck_roadmap.md).

## Install

Requires ROS 2 Lyrical, `colcon`, CMake 3.28 or newer, and PyGObject for the same Python interpreter as ROS.

```sh
cd ~/ros2_ws/src
git clone https://github.com/adityakamath/microduck_ros2.git
cd ~/ros2_ws
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src/microduck_ros2 --ignore-src -r -y --rosdistro lyrical
colcon build --packages-up-to microduck_bringup
source install/setup.bash
```

### GStreamer

The host GStreamer stack needs the Gst, GstApp, GstVideo and GstWebRTC typelibs, ICE support from libnice, H.264 and Opus decoders, and `webrtcsrc` from the [GStreamer rswebrtc plugin](https://gstreamer.freedesktop.org/documentation/rswebrtc/index.html). Use a GStreamer 1.26 or newer runtime with a compatible rswebrtc plugin. On Ubuntu, install the standard plugins and typelibs with the following packages.

```sh
sudo apt install python3-gi gir1.2-gstreamer-1.0 gir1.2-gst-plugins-base-1.0 \
  gir1.2-gst-plugins-bad-1.0 gstreamer1.0-tools gstreamer1.0-plugins-base \
  gstreamer1.0-plugins-good gstreamer1.0-plugins-bad gstreamer1.0-nice gstreamer1.0-libav
```

On macOS with [pixi](https://pixi.sh) (RoboStack), add the official GStreamer wheels to the ROS environment. conda-forge has no `rswebrtc` or `libnice`. The override keeps `setuptools` below 80, which `colcon build --symlink-install` needs. The bridge loads the wheel libraries itself, so no environment variables are needed.

```toml
[target.osx-arm64.dependencies]
pygobject = "*"

[target.osx-arm64.pypi-dependencies]
gstreamer-libs = "==1.28.10"
gstreamer-plugins-libs = "==1.28.10"
gstreamer-plugins = "==1.28.10"
gstreamer-plugins-gpl-restricted = "==1.28.10"  # x264enc, for the smoke checks
gstreamer-python = "==1.28.10"
gstreamer-cli = "==1.28.10"

[pypi-options.dependency-overrides]
setuptools = "<80"
```

Install rswebrtc for the GStreamer runtime if your distribution ships it separately. The source build instructions are in [gst-plugins-rs](https://gitlab.freedesktop.org/gstreamer/gst-plugins-rs). Check that the selected runtime can load the required elements before launching.

```sh
for element in webrtcsrc webrtcbin nicesrc rtphdrextntp64 avdec_h264 opusdec; do
  gst-inspect-1.0 "$element" >/dev/null || break
done
```

## Middleware

The ROS nodes use [Zenoh](https://github.com/ros2/rmw_zenoh) (`rmw_zenoh_cpp`). Set it in each terminal, then start one Zenoh router before the other ROS commands. Nodes find each other through the router.

```sh
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 run rmw_zenoh_cpp rmw_zenohd
```

In the pixi workspace the variable is already set, and `pixi run router` starts the router. One router per computer is enough: if one already runs, use it.

## Run

Set the robot's LAN address. The first command only observes: it does not move the robot.

```sh
ros2 launch microduck_bringup bringup.launch.py signaller:=ws://<robot-ip>:8443 rviz:=true
ros2 run microduck_bringup check --profile observe
```

## Development

### Tests

CI runs `ruff`, then the `ament` linters, the build and the unit tests on ROS 2 Lyrical, on Linux (apt) and on macOS ([pixi](pixi.toml)). The macOS job also runs the smoke checks.

On macOS, the repository is also a standalone pixi workspace. No ROS installation is necessary. Use pixi 0.87 or newer. The tests and smoke checks start their own router.

```sh
pixi run build
pixi run lint
pixi run test
pixi run smoke
```

To run the tests locally, from the workspace root:

```sh
colcon test --packages-up-to microduck_bringup
colcon test-result --verbose
```

### Smoke checks without a robot

These need GStreamer with `webrtcsink`, so only the macOS CI job runs them.

From the repository directory, source the built workspace and run the local WebRTC fixture. It sends a test camera stream and synthetic joint, IMU, odometry, localization, and ToF data through the running bridge. The checks run in sequence and exercise the real ROS nodes in each launch profile.

```sh
python3 scripts/offline_smoke.py all
```

- `deck` checks the Steam Deck drive input and release through `joy_teleop`, lazy discovery of bridge endpoints, their removal on disconnect, and telemetry recovery after reconnect.
- `teleop` checks disarmed input, speed limits, command expiry, and propagation of a robot service refusal.
- `navigation` checks the Nav2 waypoint action, stopping for a ToF obstacle, and disarming when localization is lost.
- `progress` checks that Nav2 keeps a goal active through nine seconds of turning, allows walking afterward, and aborts when the simulated body stays still.

Pass an individual scenario instead of `all` to run it on its own. Use a ROS middleware that supports localhost discovery. The runner defaults to domain 93 and checks that it is empty before each scenario. Choose another unused domain with `--domain` if needed. ROS launch logs go to `smoke-logs/` by default, or to the directory passed with `--logs`. The fixture additionally needs the GStreamer `webrtcsink` and `x264enc` elements. Nav2 and `joy_teleop` must be available in the sourced workspace for their respective scenarios.

## License

Code is licensed under Apache 2.0, see [LICENSE](LICENSE).

The robot meshes in [`microduck_description/meshes`](microduck_description/meshes/) are Copyright Pollen Robotics and licensed under [CC BY-NC-SA 4.0](microduck_description/meshes/LICENSE.md): **non-commercial use only**.
