# microduck_control

Selects the velocity command source, limits planar velocity, and provides ROS arming and stop services. It also holds the Steam Deck adapter.

## Arming and stopping

The `control/stop` service sends zero velocity and disarms the gate. The gate sends zero when the selected command source goes quiet, and disarms when safety data indicates a fault or stops arriving. Bringup routes the selected input through `control/cmd_vel` to the bridge. The robot's movement watchdog also expires commands if the WebRTC link drops.

## Steam Deck teleop

Launch `mode:=teleop` to start the Steam Deck adapter and `joy_teleop`. Start the joy driver separately on the Steam Deck. Keep the two hosts on the same ROS domain with synchronized system clocks.

```sh
ros2 run joy game_controller_node --ros-args -p autorepeat_rate:=20.0
```

This uses SDL's standardized `sensor_msgs/Joy` layout. Set `joy_topic:=...` for a remapped Joy topic. For generic `joy_node` or a custom Steam Input layout, check `ros2 topic echo /joy` and use `joy_config:=/path/to/joy_teleop.yaml` to set the indices and trigger endpoints. The default [configuration](../microduck_bringup/config/joy_teleop.yaml) includes the discrete skill bindings. [LeKiwi joy_teleop example](https://github.com/adityakamath/lekiwi_ros2/blob/b615c8cc3c3ccd2d2c7357af69614ca85d79047f/lekiwi_control/config/base_teleop.yaml) · [ROS joy layouts](https://github.com/ros-drivers/joystick_drivers/blob/ros2/joy/README.md)

| Steam Deck | Effect |
| --- | --- |
| D-pad left | Drive. Left stick translates and right stick turns. |
| D-pad up | Head. The left stick sets head pitch/yaw and the right stick sets neck pitch/head roll. |
| D-pad right | Drive and look. The left stick walks and turns, and the right stick sets head pitch/yaw. |
| D-pad down | Pose and look. The left stick raises, crouches, or leans the body and the right stick sets head pitch/yaw. |
| A / B / Y / L1 / R1 | Sit/stand, ground pick, excited, yes, and no. Each needs the corresponding skill on the connected robot. |
| X | Unbound by default. Configure a Trigger for mapped button 3. |
| L2 / R2 | Either opens the beak. R2 chirps when pressed, and L2 sustains the wheee sound while held. |
| Menu (Start) | Tap once to initialize, then tap to toggle the walking policy. Hold for 1.5 s to disarm, disable the policy and request the home pose. |
| View (Select) | Hold for 2 s to rest and 4 s to request power-off. |
| Guide (Home) | Tap to toggle the flashlight if the robot has one and the driver reports the button. |
| L3 / R3 | Press L3 to arm ROS velocity. Hold R3 to send stick commands. Releasing it sends zero velocity. |

The stick layout and native gestures follow the [Microduck gamepad map](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/docs/robot/cheatsheet.md#gamepad-configd). The ROS profile uses right-stick gaze and fixed skill bindings from YAML. The robot's paired gamepad retains gyro gaze, soccer remapping, and held-X skill chaining.

## Keyboard teleop

For keyboard teleop, launch `mode:=teleop joy:=false` and run the keyboard node in a second terminal.

```sh
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -p frame_id:=trunk_base -r cmd_vel:=cmd_vel/teleop
ros2 service call /robot/enable std_srvs/srv/SetBool '{data: true}'
ros2 service call /control/arm std_srvs/srv/SetBool '{data: true}'
ros2 service call /control/stop std_srvs/srv/Trigger '{}'
```

## License

Apache 2.0, see [LICENSE](../LICENSE). Back to the [workspace README](../README.md).
