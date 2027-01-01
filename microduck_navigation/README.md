# microduck_navigation

Runs Nav2 using the onboard occupancy map, contact odometry and ToF point cloud, and saves named places and routes.

## Navigate

For navigation, launch with `mode:=navigation rviz:=true`. Wait for an onboard map and fresh localization, then arm the gate and use **Nav2 Goal** in RViz. Select the `map` fixed frame to view global plans. Nav2 publishes to `cmd_vel/nav_unfiltered`. The Collision Monitor checks the ToF cloud and sends the result to `cmd_vel/navigation`, the gate's selected input. The gate disarms when localization becomes stale or lost. Supply `nav_params:=/path/to/nav2.yaml` to tune footprint, velocity, and sensor thresholds on the robot. The supplied profile uses forward-only path tracking and periodic replanning. The head-mounted ToF supplies limited forward coverage. The profile also exposes Nav2's `follow_waypoints` action for an ordered set of map-frame poses. Use `nav_autostart:=false` if you want to configure and activate the Nav2 nodes manually. [Nav2 waypoint follower](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/waypoint_follower/)

`microduck_navigation/navigation.launch.py` can also run alongside an existing bridge and control gate, using the same topics and frames.

Nav2 uses `PoseProgressChecker` so turning in place counts as progress. Moving more than 0.08 m or changing heading by more than 0.5 rad (about 29°) from the last recorded pose resets the eight-second timer. If neither happens in time, the controller reports a failure to make progress.

## First plan in external MuJoCo

Use a disposable simulator state directory for each run. Keep the ROS motion gate disarmed. The setup motions below go directly to the simulator's local robotd socket. Only use them in this simulated scene.

1. In a separate copy of `microduck_rl` (tested at `8d0db74`), copy `scene_backlash.xml` to `scene_apartment_backlash.xml` beside it. Add `<include file="apartment.xml" />` after the robot include and remove the floor geom. The apartment supplies the floor. Keep the backlash keyframes.
2. Start the firmware's `scripts/duck-sim` with the environment below. This requires the local simulator changes that launch mapd and connect mediad to its socket. Wait for the duck to stand.

   ```sh
   export DUCK_SIM_STATE="$(mktemp -d /tmp/duck.XXXXXX)"
   export DUCK_SIM_RL=/path/to/microduck_rl
   export DUCK_SIM_SCENE=apartment_backlash DUCK_SIM_KEYFRAME=SIT
   export DUCK_SIM_CAMERAS=a DUCK_SIM_VIEWER=0
   scripts/duck-sim
   target/debug/robotctl --map-socket "$DUCK_SIM_STATE/duck-a-map.sock" map status
   ```

3. If the mapper reports `lost (sat)`, run the same command with `map wipe` in place of `map status` **only on this newly created disposable map**. Confirm the socket path before accepting. Wait for a localized pose. Start [navigation bringup](../README.md) with `mode:=navigation signaller:=ws://127.0.0.1:8443`.
4. A stationary scan can leave unknown cells between the duck and its first observations. In the simulator shell, request a turn, pause for mapping, then walk into the observed area. These timed inputs can produce different final poses. Check the resulting plan before trying navigation.

   ```sh
   python3 - "$DUCK_SIM_STATE/duck-a.sock" <<'PY'
   import json, socket, sys, time
   with socket.socket(socket.AF_UNIX) as sock:
       sock.connect(sys.argv[1])
       for vx, yaw, samples in [(0, 0.9, 15), (0.32, 0, 22)]:
           for i in range(samples + 1):
               velocity = dict(vx=vx, vy=0, vyaw=yaw) if i < samples else dict(vx=0, vy=0, vyaw=0)
               request = dict(jsonrpc='2.0', method='robot.move', params=velocity)
               sock.sendall((json.dumps(request) + '\n').encode())
               time.sleep(0.1)
           time.sleep(6)
   PY
   ```

5. From the sourced ROS workspace at the repository root, run `python3 scripts/check_sim_plan.py`. It checks live localization and TF, asks Nav2's `ComputePathToPose` for a goal 35 cm to the left of the current heading, and checks the start, goal and path poses against the observed free cells. It sends no drive commands. A pass establishes planning connectivity only. Footprint clearance and execution still need separate checks.
6. Stop bringup and run `scripts/duck-sim down` with the same simulator environment.

## Goal runs in external MuJoCo

With the simulator and navigation bringup running and the duck mapped, run `python3 scripts/run_sim_goals.py --goals 5`. It **arms the motion gate and drives**, so use it only with a simulated duck. It picks short goals on observed free floor. For each goal it keeps the result, pose and velocity timeline, local costmap, ToF points, and the lethal cells near the duck, with the Nav2 parameters, in `sim-runs/`. `--self-check` tests its geometry without ROS.

Findings from 2026-12-31 (apartment scene, one duck):

- Turns on the spot often do not start from a stand. The cause is a dead zone of the walking policy (`velstand`, set `seed-v12`), not ROS or the bridge. It also appears with the simulator's body and the policy alone, and with the motor model used in training. With the simulator's servos, `+0.9` rad/s started 0 of 10 turns and `-0.9` 10 of 10. With the training motor model, neither started more than 2 of 10. Once the duck steps (0.15 m/s forward), `+0.9` and `-0.9` started 10 of 10. More sensor noise also helps, so a real duck can differ. Nav2 turns on the spot, so such goals can fail with "Failed to make progress".
- One "collision ahead" stop was a real object: the ToF saw it 0.4 m ahead, beside the goal.

## Named places and routes

Give each onboard map a distinct `--map-id` and places file. This is a label supplied by the operator. Use a new label and file after replacing or rebuilding the map. `save` captures the current localized planar pose. `route` stores the listed place names in order. `go` and `follow` send goals to the existing Nav2 action servers after checking for fresh localization. Arm the navigation profile before sending a goal.

```sh
ros2 run microduck_navigation places --file lab.yaml --map-id lab save home
# After moving the duck to the desk
ros2 run microduck_navigation places --file lab.yaml --map-id lab save desk
ros2 run microduck_navigation places --file lab.yaml --map-id lab route round_trip home desk home
ros2 run microduck_navigation places --file lab.yaml --map-id lab go desk
ros2 run microduck_navigation places --file lab.yaml --map-id lab follow round_trip
```

Use `list` to inspect the file. Ctrl+C requests cancellation of a goal sent by this CLI.

## License

Apache 2.0, see [LICENSE](../LICENSE). Back to the [workspace README](../README.md).
