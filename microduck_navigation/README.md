# microduck_navigation

Runs Nav2 using the onboard occupancy map, contact odometry and ToF point cloud, and saves named places and routes.

## Navigate

For navigation, launch with `mode:=navigation rviz:=true`. Wait for an onboard map and fresh localization, then arm the gate and use **Nav2 Goal** in RViz. Select the `map` fixed frame to view global plans. Nav2 publishes to `cmd_vel/nav_unfiltered`. The Collision Monitor checks the ToF cloud and sends the result to `cmd_vel/navigation`, the gate's selected input. The gate disarms when localization becomes stale or lost. Supply `nav_params:=/path/to/nav2.yaml` to tune footprint, velocity, and sensor thresholds on the robot. The supplied profile uses forward-only path tracking and periodic replanning. The head-mounted ToF supplies limited forward coverage. The profile also exposes Nav2's `follow_waypoints` action for an ordered set of map-frame poses. Use `nav_autostart:=false` if you want to configure and activate the Nav2 nodes manually. [Nav2 waypoint follower](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/waypoint_follower/)

`microduck_navigation/navigation.launch.py` can also run alongside an existing bridge and control gate, using the same topics and frames.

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
