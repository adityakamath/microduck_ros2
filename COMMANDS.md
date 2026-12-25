# Microduck command API

This inventory covers Microduck API 79 at checkout `73e7e31d`, including media methods handled outside the shared JSON-RPC router. The [bridge command reference](README.md#bridge-command-interfaces) lists the implemented ROS interfaces. Other mappings below describe possible additions.

## How people drive it

- **WebRTC console and programmatic clients** send JSON-RPC intents on the control channel. The console converts its drive input to a velocity twist and sends `robot.move`, and its skill picker sends `robot.do`. WebRTC also accepts four neck and head angles via `robot.head`, a gaze point via `robot.look`, body offsets via `robot.pose`, and beak opening via `robot.mouth`. Walking and skill policies own the leg joints. The wire API has no arbitrary joint-state, full-body trajectory, actuator effort, or raw motor-register command. [Console source](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/mediad/webclient/index.html) · [Control loop design](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/docs/design/robotd-design.md#24-safety)
- **Physical Bluetooth gamepad** input goes through `padd`, which interprets stick, trigger, and button data into the same robot intents. This differs from the phone's authenticated BLE JSON-RPC interface. The WebRTC request `pad.input` subscribes to hardware pad events observed by the robot. [Gamepad pairing](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/docs/robot/pair-a-gamepad.md) · [Protocol and routes](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs)
- **UDP pad emulation** accepts normalized sticks, triggers, and button bits in a binary datagram on the LAN, port 4210 by default. This is how `duckctl udp-pad` sends controller state. `netpadd` runs the same gamepad mapping as `padd`. It is off by default, unauthenticated when enabled, and takes the Bluetooth pad's place. [UDP pad guide](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/docs/robot/udp-pad.md#writing-your-own-sender) · [Shared pad mapping](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/pad-map/src)
- **Onboard clients** such as `robotctl`, `padd`, and `autod` use local Unix sockets. The daemon owns command arbitration, policy inference, actuator limits, and the movement watchdog. The owner-authenticated rendezvous also has a control-only JSON-RPC lane, distinct from the direct WebRTC session configured by this project. [Architecture](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/docs/design/architecture.md) · [Remote access](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/docs/design/remote-access-design.md) · [Rendezvous lane](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/mediad/src/relay.rs)

## ROS 2 command interfaces

| Microduck method | Wire inputs and semantics | ROS 2 interface |
| --- | --- | --- |
| `robot.move` | `vx` forward, `vy` left in m/s, and `vyaw` left-turn rate in rad/s, in the trunk frame. | `geometry_msgs/msg/TwistStamped` using `linear.x`, `linear.y`, and `angular.z`. Bringup routes the active source through the motion gate to the bridge. |
| `robot.head` | `neck_pitch`, `head_pitch`, `head_yaw`, and `head_roll` in radians. Optional `alpha` is the smoothing gain for that target. | The bridge accepts a `trajectory_msgs/msg/JointTrajectory` containing one immediate position point for the four named joints. Interpolate timed trajectories upstream. |
| `robot.look` | `x`, `y`, `z` in metres relative to the trunk and optional `neck_pitch`. The robot solves IK and reports its resulting target and clamping. | `geometry_msgs/msg/PointStamped` for gaze with default neck posture, or a typed service to include posture and return the solve result. |
| `robot.pose` | Standing offsets `z` in metres and `roll`, `pitch` in radians. `active: false` clears the pose. | The bridge accepts `geometry_msgs/msg/PoseStamped` with Z, roll, and pitch. The identity pose clears the offset. |
| `robot.mouth` | `open` is a fraction from 0 to 1. | A single `jaw` position in `trajectory_msgs/msg/JointTrajectory` maps the firmware's −5° to 30° range to 0–1. |
| `robot.stop` | Zeroes the velocity. The robot retains its standing control. | `std_srvs/srv/Trigger`. Keep separate from relaxation and motor power. |
| `robot.enable` | `on` enables or disables policy execution. `toggle` is the gamepad-style state flip. | `std_srvs/srv/SetBool` for explicit enable or disable. |
| `robot.init`, `robot.relax`, `robot.rest`, `robot.shutdown` | Initialize and ramp to home, cut torque, sit then enter the rest posture and reboot the servos, or sit and power off. | Individual `std_srvs/srv/Trigger` endpoints. Preserve robot refusals and return the start acknowledgment. |
| `robot.rebootMotors` | `ids` selects servo IDs. An empty list selects all. | Typed service with servo IDs and response. |
| `robot.do` | `skill` is a name reported by `robot.skills` or `robot.subscribe`. The optional three-value `command` is policy-specific and accepted only for a configured, ranged skill. | Typed skill service for start and acceptance. A ROS action needs a way to confirm completion and implement cancellation semantics. |
| `robot.autonomous`, `robot.theremin`, `robot.laserTrack` | Each has an `active` flag. | Individual `std_srvs/srv/SetBool` services. |
| `robot.soccer`, `robot.chorale` | Soccer accepts `active` and `autonomous`. Chorale accepts `active` and an optional `piece` and is a local RPC. | Separate typed services. |
| `robot.sound`, `robot.flashlight`, `robot.setVolume` | Tagged built-in sound with optional hold, flashlight with on/toggle, color and optional brightness, and volume percentage. | Separate typed services. A held sound needs the protocol's refresh and release semantics. |
| `media.stream` and administrative methods below | Operations include runtime configuration, policy and firmware changes, account and network setup, mapping, NFC and photos. | Typed, explicitly scoped services for operations exposed to ROS. Read-only data can remain topics where it represents observable state. |
| Physical and emulated pad input | Controller-specific axes and button layout. UDP emulation delegates pad interpretation to the robot. | `sensor_msgs/msg/Joy` behind a configured controller profile. A WebRTC teleop node can map it to motion, gaze, and discrete intents. |

Publish measured angles on `joint_states`. Use separate command topics or services for command input. Send continuous `robot.move`, `robot.head`, `robot.pose`, and `robot.mouth` intents as JSON-RPC notifications without IDs. Send discrete calls as requests with IDs so ROS callers can receive acceptance or refusal. Forward fresh, validated commands only. In particular, repeatedly sending a cached nonzero twist would keep the robot's movement watchdog alive after the ROS publisher disappears. Its default timeout is 500 ms. [Wire conventions](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L1035) · [Safety defaults](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/robotd-params/src/lib.rs#L3541) · [ROS common interfaces](https://github.com/ros2/common_interfaces)

## Complete JSON-RPC method inventory

**WebRTC** means the Microduck control data channel. The owner-authenticated rendezvous control lane uses the same shared RPC permission table. **BLE** means the authenticated Microduck BLE JSON-RPC transport. **Local** means onboard Unix IPC, subject to socket and daemon authorization. A route marked **Yes** means the transport can forward the method. The method can still depend on hardware, configuration, policy availability, or permissions. Parameter type names are the Rust wire schemas, with an em dash for an empty request. See the source for exact parameter fields and return types. [JSON-RPC schemas](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L1612) · [WebRTC router](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/mediad/src/route.rs#L40) · [BLE router](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/btd/src/route.rs#L66)

### Handshake and robot control

| Method | Parameters | WebRTC | BLE | Local |
| --- | --- | --- | --- | --- |
| `chorale.beacon` | [`ChoraleAdvertise`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L7316) | — | — | Internal |
| `chorale.download` | [`ChoraleDownloadParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4225) | — | — | Yes |
| `chorale.heard` | [`ChoraleHeard`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L7332) | — | — | Internal |
| `chorale.remove` | [`ChoraleRemoveParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4238) | — | — | Yes |
| `chorale.subscribe` | — | — | — | Internal |
| `hello` | [`HelloParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3090) | Yes | Yes | Yes |
| `pad.bind` | [`PadBindParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L6724) | Yes | Yes | Yes |
| `pad.bindings` | — | Yes | Yes | Yes |
| `pad.forget` | [`PadForgetParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L5039) | Yes | Yes | Yes |
| `pad.input` | — | Yes | — | Yes |
| `pad.pair` | [`PadPairParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L5015) | — | Yes | Yes |
| `pad.status` | — | Yes | Yes | Yes |
| `robot.autonomous` | [`AutonomyParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3725) | Yes | Yes | Yes |
| `robot.chorale` | [`ChoraleParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L7260) | — | — | Yes |
| `robot.chorale_pieces` | — | — | — | Yes |
| `robot.do` | [`DoParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3988) | Yes | Yes | Yes |
| `robot.enable` | [`EnableParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4790) | Yes | Yes | Yes |
| `robot.flashlight` | [`FlashlightParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3261) | Yes | Yes | Yes |
| `robot.head` | [`HeadParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3134) | Yes | — | Yes |
| `robot.health` | — | Yes | Yes | Yes |
| `robot.init` | — | Yes | Yes | Yes |
| `robot.laserTrack` | [`LaserTrackParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3345) | Yes | Yes | Yes |
| `robot.loadPolicy` | [`LoadPolicyParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4105) | Yes | Yes | Yes |
| `robot.look` | [`LookParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3157) | Yes | — | Yes |
| `robot.mode` | — | Yes | Yes | Yes |
| `robot.model` | — | Yes | Yes | Yes |
| `robot.modelApi` | — | — | — | Yes |
| `robot.mouth` | [`MouthParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4046) | Yes | — | Yes |
| `robot.move` | [`MoveParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3118) | Yes | — | Yes |
| `robot.policies` | — | Yes | Yes | Yes |
| `robot.pose` | [`PoseParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4022) | Yes | — | Yes |
| `robot.rebootMotors` | [`RebootMotorsParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3982) | Yes | Yes | Yes |
| `robot.relax` | — | Yes | — | Yes |
| `robot.reloadPolicies` | — | Yes | Yes | Yes |
| `robot.removeSkill` | [`SkillNameParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L6686) | Yes | Yes | Yes |
| `robot.rest` | — | Yes | Yes | Yes |
| `robot.safeToRestart` | — | — | — | Yes |
| `robot.setMode` | [`SetModeParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4054) | — | Yes | Yes |
| `robot.setSkill` | [`SkillParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L6637) | Yes | Yes | Yes |
| `robot.setVolume` | [`VolumeParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L6705) | Yes | Yes | Yes |
| `robot.shutdown` | — | Yes | — | Yes |
| `robot.skills` | — | Yes | Yes | Yes |
| `robot.soccer` | [`SoccerParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3716) | Yes | Yes | Yes |
| `robot.sound` | [`SoundParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3219) | Yes | Yes | Yes |
| `robot.stop` | — | Yes | — | Yes |
| `robot.subscribe` | [`SubscribeParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4739) | Yes | — | Yes |
| `robot.theremin` | [`ThereminParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3275) | Yes | Yes | Yes |
| `robot.vetbook` | — | Yes | Yes | Yes |
| `robot.vetbookNote` | `VetbookNoteParams` | — | Yes | Yes |
| `robot.vetbookTally` | `VetbookTallyParams` | — | — | Internal |
| `robot.volume` | — | Yes | Yes | Yes |

### Sensors and mapping

| Method | Parameters | WebRTC | BLE | Local |
| --- | --- | --- | --- | --- |
| `head_imu.stream` | — | Yes | — | Yes |
| `map.grid` | [`MapGridParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L7119) | Yes | — | Yes |
| `map.status` | — | Yes | — | Yes |
| `map.stream` | — | Yes | — | Yes |
| `map.wipe` | — | Yes | — | Yes |
| `tof.stream` | — | Yes | — | Yes |

### Policies, detectors, software and OS updates

| Method | Parameters | WebRTC | BLE | Local |
| --- | --- | --- | --- | --- |
| `detector.check` | [`DetectorSelect`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4215) | Yes | Yes | Yes |
| `detector.install` | [`DetectorInstallParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4276) | Yes | Yes | Yes |
| `os.apply` | [`OsApplyParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4521) | Yes | Yes | Yes |
| `os.check` | — | Yes | Yes | Yes |
| `os.set` | [`OsSetParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4544) | Yes | Yes | Yes |
| `os.status` | — | Yes | Yes | Yes |
| `os.switch` | [`OsSwitchParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4535) | Yes | Yes | Yes |
| `policy.check` | — | Yes | Yes | Yes |
| `policy.fetch` | [`PolicyFetchParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4326) | Yes | Yes | Yes |
| `policy.install` | [`PolicyInstallParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4205) | Yes | Yes | Yes |
| `policy.search` | [`PolicySearchParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4392) | Yes | Yes | Yes |
| `update.apply` | [`ApplyParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4876) | — | Yes | Yes |
| `update.check` | [`ComponentParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3099) | Yes | Yes | Yes |
| `update.listInstalled` | [`ComponentParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3099) | Yes | Yes | Yes |
| `update.log` | [`LogParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4900) | Yes | Yes | Yes |
| `update.pin` | [`PinParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4892) | — | — | Yes |
| `update.resetToGolden` | [`ComponentParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3099) | — | — | Yes |
| `update.rollback` | [`ComponentParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3099) | — | Yes | Yes |
| `update.select` | [`SelectParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4885) | — | Yes | Yes |
| `update.show` | [`ShowParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4907) | Yes | Yes | Yes |
| `update.status` | — | Yes | Yes | Yes |
| `update.subscribe` | — | Yes | Yes | Yes |

### System, network, account and telemetry

| Method | Parameters | WebRTC | BLE | Local |
| --- | --- | --- | --- | --- |
| `account.login` | [`AccountLoginParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4399) | Yes | Yes | Yes |
| `account.logout` | — | Yes | Yes | Yes |
| `account.status` | — | Yes | Yes | Yes |
| `net.connect` | [`NetConnectParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4922) | — | Yes | Yes |
| `net.forget` | [`NetForgetParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4951) | — | Yes | Yes |
| `net.scan` | — | Yes | Yes | Yes |
| `net.status` | — | Yes | Yes | Yes |
| `system.authenticate` | [`AuthenticateParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4976) | — | Transport | — |
| `system.info` | — | Yes | Yes | Yes |
| `system.logs` | [`LogsParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L6531) | Yes | Yes | Yes |
| `system.pairingPin` | — | — | — | Yes |
| `system.reboot` | — | Yes | Yes | Yes |
| `system.services` | — | Yes | Yes | Yes |
| `system.setLooks` | [`SetLooksParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4964) | Yes | Yes | Yes |
| `system.setName` | [`SetNameParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4957) | Yes | Yes | Yes |
| `system.setPairingPin` | [`SetPairingPinParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L5006) | — | — | Yes |
| `telemetry.set` | [`TelemetrySetParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4579) | Yes | Yes | Yes |
| `telemetry.status` | — | Yes | Yes | Yes |
| `vetbook.share` | [`VetbookShareParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L4484) | — | Yes | Yes |

### NFC and photos

| Method | Parameters | WebRTC | BLE | Local |
| --- | --- | --- | --- | --- |
| `nfc.hold` | [`NfcHoldParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3422) | — | Yes | Yes |
| `nfc.read` | [`NfcReadParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3401) | — | Yes | Yes |
| `nfc.write` | [`NfcWriteParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3375) | — | Yes | Yes |
| `photo.delete` | [`PhotoDeleteParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3541) | — | Yes | Yes |
| `photo.get` | [`PhotoGetParams`](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L3490) | — | Yes | Yes |
| `photo.list` | — | — | Yes | Yes |
| `photo.take` | — | Yes | Yes | Yes |

### Media-specific methods and traffic

| Method | Inputs and purpose | Availability |
| --- | --- | --- |
| `media.video` | Empty request. Reads current camera dimensions, mount rotation, and intrinsics if known. | Mediad WebRTC session. |
| `media.stream` | No `url` reads status. `url: null` stops. A URL starts the frame-only push, with optional `fps`, `longest`, `quality`, and `encoding`. | Mediad WebRTC session. |
| `media.frame` | Empty request for one fresh JPEG and its metadata. | Mediad local socket. The console's read-only HTTP `GET /frame` wraps this call. |
| `media.laser` | Opens the laser detection stream with optional detection tuning. | Mediad local socket. |
| `media.ball` | Opens the ball detection stream with optional detection tuning. | Mediad local socket. |
| `media.detect` | Opens the object detection stream and selects configured detector names. | Mediad local socket. |

The robot also accepts an incoming Opus track for talk-back audio on WebRTC. This is media, independent of the JSON-RPC sound intent. Signalling traffic sets up the peer connection. Robot-originated notifications such as `robot.state`, `map.state`, `pad.report`, `head_imu.frame`, `tof.frame`, and `update.progress` are data emitted by subscriptions. Chorale beacons and observations are internal traffic between robot daemons. [Media methods](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/duck-ipc-proto/src/lib.rs#L971) · [Session methods](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/mediad/src/session.rs#L238) · [WebRTC design](https://github.com/pollen-robotics/microduck/blob/73e7e31dc125d616ba00f10799683a1272535f7b/docs/design/remote-webrtc.md#2-audio)
