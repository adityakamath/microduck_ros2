# microduck_bringup

Starts the observation, teleoperation, or navigation profile with optional RViz. It also provides the readiness check, recording and replay.

## Profiles

```sh
# Observation only: motion forwarding is disabled
ros2 launch microduck_bringup bringup.launch.py signaller:=ws://<robot-ip>:8443 rviz:=true
```

Add `mode:=teleop` ([control package](../microduck_control/README.md)) or `mode:=navigation` ([navigation package](../microduck_navigation/README.md)).

## Connect to an external MuJoCo simulator

Use the existing `duck-body` simulator from [Microduck RL](https://github.com/pollen-robotics/microduck_rl) and start it from the `microduck` checkout with the upstream `duck-sim` script. Enable a camera so the script starts `mediad`, which provides the WebRTC endpoint for video and the robot control channel. Use a simulator checkout whose `duck-body --help` lists `--cameras`. See the [Microduck simulator setup](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/docs/robot/simulation.md) for dependencies and available scenes.

```sh
# In the microduck checkout, with the external simulator environment ready.
DUCK_SIM_RL=/path/to/microduck_rl DUCK_SIM_CAMERAS=a DUCK_SIM_VIEWER=0 scripts/duck-sim up
```

In a terminal with the built ROS workspace sourced, use a ROS domain reserved for this simulator session.

```sh
export ROS_DOMAIN_ID=94
ros2 launch microduck_bringup sim.launch.py
```

The launch connects to `ws://127.0.0.1:8443` by default. Override `signaller:=ws://host:port` if the external simulator uses a different reachable endpoint. It starts in observe mode and accepts the usual bringup options, including `rviz:=true` and `mode:=teleop`. It uses ROS wall time, as the Microduck daemons run on wall time. The simulator process stays under the control of its own launcher.

Run `ros2 run microduck_bringup check --profile observe` in another terminal using the same ROS domain. For teleop, select `mode:=teleop` and arm using the usual control flow. The upstream `duck-sim up` command supplies ToF and odometry. Running Nav2 also requires a map and live localization from the external daemons. Run `scripts/duck-sim down` from the `microduck` checkout to stop a simulator you started with that script. If the simulator is up but the bridge cannot connect, check `duck-a-media.log` in the simulator state directory for errors starting the WebRTC endpoint.

On the tested macOS ROS environment, raw images arrived intermittently with Fast DDS. Setting `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` in both ROS terminals gave a fresh camera stream in the readiness check.

## Readiness, recording, and offline replay

Run the check while the bridge is publishing. The profile selects which observations must be present. The navigation profile checks fresh safety and localization, the map and its TF chain, and the ToF cloud. Add `--require-joy` to check the external Joy stream. The process exits with status 1 when a required check fails.

```sh
ros2 run microduck_bringup check --profile observe
ros2 run microduck_bringup check --profile navigation --wait 8
```

Record into a new directory and press Ctrl+C when finished. Replay uses simulated time and defaults to ROS domain 74. Choose an unused `replay_domain` if that domain is in use. Both profiles use the same allowlist of telemetry and TF, including requested and applied velocity for inspection. Raw camera images make bags large: a simulator session took about 16 MiB per second. The replay profile starts a bag player and optional RViz.

```sh
ros2 launch microduck_bringup record.launch.py output:=duck-session
ros2 launch microduck_bringup replay.launch.py bag:=duck-session rviz:=true
```

## License

Apache 2.0, see [LICENSE](../LICENSE). Back to the [workspace README](../README.md).
