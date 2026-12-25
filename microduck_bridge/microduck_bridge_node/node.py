"""Publish the robot's incoming state as ROS messages and TF."""

from array import array
import json
import math
from queue import Empty
import struct
import time
from urllib.parse import urlsplit

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import (
    Pose,
    PoseArray,
    PoseStamped,
    TransformStamped,
    TwistStamped,
    Vector3Stamped,
)
from microduck_bridge.msg import AudioFrame, JointTelemetry
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import (
    BatteryState,
    CameraInfo,
    Image,
    Imu,
    JointState,
    PointCloud2,
    PointField,
    Temperature,
)
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster

from .commands import Commands
from .conversions import (
    base_position,
    diagnostic_values,
    map_from_odom,
    multiply_quaternions,
    occupancy,
    OdomHistory,
    planar_pose,
    quaternion,
    RobotClock,
    tof_points,
    yaw_quaternion,
)
from .webrtc import WebRTC

API_VERSION = 79
TRUNK_HEIGHT = 0.105
SENSOR_FRAMES = {'camera': 'camera_optical_frame', 'tof': 'tof_link', 'head_imu': 'head_imu_link'}
XYZ_FIELDS = [
    PointField(name=axis, offset=4 * index, datatype=PointField.FLOAT32, count=1)
    for index, axis in enumerate('xyz')
]

STATUS_TOPICS = {
    'hello': 'system/api_status',
    'system.info': 'system/info',
    'telemetry.status': 'system/usage_telemetry',
    'update.status': 'system/update_status',
    'update.progress': 'system/update_progress',
    'robot.subscribe': 'robot/policy_status',
    'robot.mode': 'robot/mode_status',
    'robot.look': 'robot/gaze_status',
    'robot.model': 'robot/model_info',
    'media.video': 'camera/stream_status',
    'tof.stream': 'tof/device_status',
    'head_imu.stream': 'head_imu/device_status',
    'map.stream': 'localization/status',
    'map.status': 'localization/status',
}
ROBOT_STATUS_TOPICS = (
    'robot/control_status',
    'robot/safety_status',
    'robot/hearing',
    'robot/behavior_status',
)
BEHAVIORS = ('theremin', 'laser', 'soccer', 'follow', 'chorale')


def set_xyz(message, values):
    message.x, message.y, message.z = map(float, values)


def set_quaternion(message, values):
    message.x, message.y, message.z, message.w = values


def set_pose(message, position, orientation):
    set_xyz(message.position, position)
    set_quaternion(message.orientation, orientation)


def imu_message(header, sample):
    msg = Imu(header=header)
    set_xyz(msg.angular_velocity, sample['gyro'])
    if 'accel' in sample:
        set_xyz(msg.linear_acceleration, sample['accel'])
    else:
        msg.linear_acceleration_covariance[0] = -1.0
    try:
        set_quaternion(msg.orientation, quaternion(sample['quat']))
    except (KeyError, ValueError):
        msg.orientation.w = 1.0
        msg.orientation_covariance[0] = -1.0
    return msg


class Bridge(Node):

    def __init__(self):
        super().__init__('microduck_bridge')
        self.declare_parameter('signaller', 'ws://127.0.0.1:8443')
        self.declare_parameter('peer_id', '')
        self.declare_parameter('motion_commands', False)
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('publish_odom_tf', True)
        self.declare_parameter('publish_map_tf', True)
        self.uri = self.get_parameter('signaller').value
        if urlsplit(self.uri).scheme not in ('ws', 'wss') or not urlsplit(self.uri).hostname:
            raise ValueError('signaller must be a ws:// or wss:// URL')
        self.peer_id = self.get_parameter('peer_id').value
        self.tf = None
        self.publish_tf = self.get_parameter('publish_tf').value
        self.publish_odom_tf = self.get_parameter('publish_odom_tf').value
        self.publish_map_tf = self.get_parameter('publish_map_tf').value

        self.outputs = {}
        self.last_output = {}
        # These are snapshots and event streams. Keep their most recent state for this session.
        self.snapshots = {*STATUS_TOPICS.values(), '/diagnostics', 'map', 'map/keyframes'}
        self.status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.sensor_topics = {
            'joint_telemetry',
            'motion/requested',
            'motion/applied',
            'robot/gravity',
            'robot/link_poses',
            'imu/data',
            'head_imu/data',
            'head_imu/temperature',
            'tof/points',
            'tof/status',
            'tof/range_raw',
            'camera/image_raw',
            'camera/camera_info',
            'audio',
            *ROBOT_STATUS_TOPICS,
        }

        self.handlers = {
            'robot.state': self._robot_state,
            'robot.model': self._model,
            'robot.health': self._health,
            'media.video': self._video_info,
            'tof.frame': self._tof,
            'head_imu.frame': self._head_imu,
            'map.state': self._map_state,
            'map.grid': self._grid,
            'update.progress': self._update_progress,
        }

        self.transport = WebRTC(self.uri, self.peer_id)
        self._reset_session()
        self.connected_at = time.monotonic()
        self.reconnect_at = 0.0
        self.transport.start()
        self.commands = Commands(self) if self.get_parameter('motion_commands').value else None
        steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.01, self._tick, clock=steady_clock)
        self.create_timer(0.25, self._refresh_endpoints, clock=steady_clock)

    def _reset_session(self):
        self.pending = {}
        self.command_replies = {}
        self.update_progress = {}
        self.request_id = 0
        self.last_state = None
        self.started_rpc = False
        self.command_session_start_ns = None
        self.next_health = 0.0
        self.next_map = 0.0
        self.next_system = 0.0
        self.robot_clock = RobotClock()
        self.ros_clock_offset = self.get_clock().now().nanoseconds - time.monotonic_ns()
        self.odom_history = OdomHistory()
        self.joint_names = []
        self.beams = []
        self.video_meta = {}
        self.map_alignment = None
        self.latest_map = None
        self.map_source_ns = 0
        self.localization_state = None
        self.last_robot_time = None
        self.last_robot_uptime = None

    def close(self):
        for reply in self.command_replies.values():
            reply.set_result((False, 'Microduck disconnected before replying'))
        self.command_replies.clear()
        if self.commands is not None:
            self.commands.active_skills.clear()
        for topic in list(self.outputs):
            if topic != '/diagnostics':
                self._retire(topic)
        if self.tf is not None:
            self.destroy_publisher(self.tf.pub_tf)
            self.tf = None
        if self.transport is not None:
            self.transport.close()
            self.transport = None

    def _disconnect(self, reason):
        self.get_logger().warning(f'{reason}. Reconnecting.')
        self._diagnostic(
            self._header('', time.monotonic_ns()), 'connection', DiagnosticStatus.ERROR, reason
        )
        self.close()
        self.reconnect_at = time.monotonic() + 2.0

    def _finish_command(self, ident, result):
        future = self.command_replies.pop(ident, None)
        if future is not None:
            future.set_result(result)

    async def command_rpc(self, method, params):
        ident = self._request(method, params, unique=False)
        if ident is None:
            return False, 'Microduck control channel closed'
        future = Future()
        self.command_replies[ident] = future
        return await future

    def _request(self, method, params=None, unique=True):
        # Polls and streams keep one request in flight. Commands must all reach the robot.
        if unique and any(name == method for name, _ in self.pending.values()):
            return
        self.request_id += 1
        call = {'jsonrpc': '2.0', 'id': self.request_id, 'method': method, 'params': params or {}}
        if self._send_json(call):
            # updaterd starts the stream with notifications and sends no acceptance reply.
            deadline = None if method == 'update.subscribe' else time.monotonic() + 8.0
            self.pending[self.request_id] = (method, deadline)
            return self.request_id
        return None

    def _send_json(self, payload):
        return self.transport.send(json.dumps(payload))

    def _tick(self):
        now = time.monotonic()
        # The system clock can step (NTP, suspend) while the session stays up.
        self.ros_clock_offset = self.get_clock().now().nanoseconds - time.monotonic_ns()
        if self.transport is None:
            if now >= self.reconnect_at:
                self._reset_session()
                self.transport = WebRTC(self.uri, self.peer_id)
                self.connected_at = now
                self.transport.start()
            return
        failure = self.transport.check()
        if failure is not None:
            self._disconnect(failure)
            return
        if not self.transport.ready:
            if now - self.connected_at > 15.0:
                self._disconnect('WebRTC control channel timed out')
            return
        if not self.started_rpc:
            self.started_rpc = True
            self.command_session_start_ns = self.get_clock().now().nanoseconds
            self.get_logger().info('Microduck WebRTC control channel opened')
            self._diagnostic(
                self._header('', time.monotonic_ns()),
                'connection',
                DiagnosticStatus.OK,
                'Connected',
            )
            self._request('hello', {'api_version': API_VERSION, 'client': 'microduck_bridge'})
            for method in (
                'robot.subscribe',
                'robot.model',
                'media.video',
                'tof.stream',
                'head_imu.stream',
                'map.stream',
                'update.subscribe',
                'robot.mode',
            ):
                self._request(method)

        for _ in range(64):
            try:
                received_ns, line = self.transport.incoming.get_nowait()
            except Empty:
                break
            try:
                self._receive(received_ns, line)
            except (IndexError, KeyError, TypeError, ValueError, OverflowError) as error:
                self.get_logger().warning(
                    f'Malformed robot message: {error}', throttle_duration_sec=5.0
                )

        for ident, (method, deadline) in list(self.pending.items()):
            if deadline is not None and now > deadline:
                del self.pending[ident]
                self._finish_command(ident, (False, 'Timed out waiting for the robot'))
                self._diagnostic(
                    self._header('', time.monotonic_ns()),
                    method,
                    DiagnosticStatus.WARN,
                    'RPC timed out',
                )
        if now >= self.next_health:
            self.next_health = now + 2.0
            self._request('robot.health')
            self._request('map.status')
        if now >= self.next_system:
            self.next_system = now + 10.0
            self._request('system.info')
            self._request('telemetry.status')
            self._request('update.status')
        if now >= self.next_map:
            self.next_map = now + 2.0
            self._request('map.grid')
        if self.last_state is not None and time.monotonic_ns() - self.last_state > 5_000_000_000:
            self._disconnect('robot.state stopped')
            return

        try:
            self._media()
        except (TypeError, ValueError, OverflowError) as error:
            self.get_logger().warning(
                f'Malformed media sample: {error}', throttle_duration_sec=5.0
            )

    def _receive(self, received_ns, line):
        envelope = json.loads(line)
        if not isinstance(envelope, dict):
            raise ValueError('JSON-RPC envelope must be an object')
        method = envelope.get('method')
        payload = envelope.get('params')
        if method is None:
            ident = envelope.get('id')
            method, _ = self.pending.pop(ident, ('', 0))
            payload = envelope.get('result')
            if ident in self.command_replies:
                if 'error' in envelope:
                    self._finish_command(
                        ident, (False, envelope['error'].get('message', 'RPC error'))
                    )
                elif isinstance(payload, dict) and isinstance(payload.get('accepted'), bool):
                    accepted = payload['accepted']
                    self._finish_command(
                        ident,
                        (
                            accepted,
                            payload.get('reason')
                            or ('Accepted' if accepted else 'Refused by Microduck'),
                        ),
                    )
                else:
                    self._finish_command(ident, (False, 'Invalid command acknowledgment'))
        if isinstance(payload, dict):
            nested_state = payload.get('state')
            nested_stamp = nested_state.get('t_ns', 0) if isinstance(nested_state, dict) else 0
            source_ns = int(payload.get('t_ns', nested_stamp))
            if source_ns < 0:
                raise ValueError('negative robot timestamp')
        else:
            source_ns = 0
        if method == 'robot.state' and isinstance(payload, dict):
            uptime = payload.get('t')
            if (source_ns and self.last_robot_time and source_ns < self.last_robot_time) or (
                uptime is not None
                and self.last_robot_uptime is not None
                and uptime < self.last_robot_uptime
            ):
                self.robot_clock = RobotClock()
                self.odom_history = OdomHistory()
                self.map_alignment = None
                self.latest_map = None
                self.map_source_ns = 0
            self.last_robot_time = source_ns
            self.last_robot_uptime = uptime
            self.last_state = received_ns
            self.robot_clock.anchor(source_ns, received_ns)

        header = self._header('', received_ns, source_ns)
        if 'error' in envelope:
            error = envelope['error']
            level = DiagnosticStatus.WARN
            if method == 'robot.subscribe':
                level = DiagnosticStatus.ERROR
            name = method or 'rpc'
            self._diagnostic(header, name, level, error.get('message', 'RPC error'), error)
            if method in STATUS_TOPICS:
                self._diagnostic(
                    header,
                    name,
                    level,
                    error.get('message', 'RPC error'),
                    error,
                    topic=STATUS_TOPICS[method],
                )
            return
        if method == 'update.status' and isinstance(payload, list):
            statuses = [self._component_status(component) for component in payload]
            self._publish('system/update_status', DiagnosticArray(header=header, status=statuses))
            return
        if not isinstance(payload, dict):
            return
        if method in self.handlers:
            self.handlers[method](payload, header, received_ns)
        elif method in STATUS_TOPICS:
            self._describe_status(method, payload, header, received_ns)

    def _describe_status(self, method, payload, header, received_ns):
        state = payload.get('state') if method.startswith('map.') else None
        reason = payload.get('unavailable')
        if method == 'robot.subscribe' and self.commands is not None and payload.get('accepted'):
            skills = list(payload.get('skills', []))
            if payload.get('sitstand'):
                skills.append('sit_toggle')
            if payload.get('ground_pick'):
                skills.append('ground_pick')
            self.commands.update_skills(skills)
        if method == 'robot.look' and payload.get('clamped'):
            reason = 'Gaze target was clamped by the robot'
        if state and not state.get('pose'):
            reason = reason or state.get('lost') or 'Waiting for map pose'
        if payload.get('accepted') is False:
            reason = reason or 'Subscription rejected'
        if method == 'hello' and payload.get('api_version') != API_VERSION:
            reason = f"Robot API {payload.get('api_version')}, bridge API {API_VERSION}"
            self.get_logger().warning(reason)
        summary = reason or payload.get('phase') or 'OK'
        level = DiagnosticStatus.WARN if reason else DiagnosticStatus.OK
        self._diagnostic(header, method, level, summary, payload, topic=STATUS_TOPICS[method])
        if reason and method in (
            'hello',
            'robot.subscribe',
            'tof.stream',
            'head_imu.stream',
            'map.stream',
        ):
            self._diagnostic(header, method, level, summary, payload)
        if method == 'map.stream' and state:
            self._map_state(state, header, received_ns)

    def _header(self, frame, received_ns, source_ns=0):
        local = self.robot_clock.local(source_ns, received_ns)
        if self.get_parameter('use_sim_time').value:
            stamp = self.get_clock().now().to_msg()
        else:
            stamp = Time(nanoseconds=max(0, local + self.ros_clock_offset)).to_msg()
        return Header(stamp=stamp, frame_id=frame)

    def _publish(self, topic, message):
        publisher = self.outputs.get(topic)
        if publisher is None:
            if topic in self.sensor_topics:
                qos = qos_profile_sensor_data
            elif (
                topic in self.snapshots and topic != '/diagnostics'
            ) or topic == 'localization/state':
                qos = self.status_qos
            else:
                qos = 10
            publisher = self.create_publisher(type(message), topic, qos)
            self.outputs[topic] = publisher
        self.last_output[topic] = time.monotonic()
        publisher.publish(message)

    def _retire(self, topic):
        publisher = self.outputs.pop(topic, None)
        self.last_output.pop(topic, None)
        if publisher is not None:
            self.destroy_publisher(publisher)

    def _refresh_endpoints(self):
        if self.commands is not None:
            self.commands.refresh_subscriptions()
        now = time.monotonic()
        for topic, last_seen in list(self.last_output.items()):
            # Health RPCs arrive every two seconds. Streaming topics can expire sooner.
            timeout = 2.0 if topic in self.sensor_topics else 5.0
            if topic not in self.snapshots and now - last_seen >= timeout:
                self._retire(topic)

    def _status(self, name, level, summary, values):
        return DiagnosticStatus(
            name=f'microduck/{name}',
            hardware_id=urlsplit(self.uri).hostname or 'microduck',
            level=level,
            message=str(summary),
            values=[
                KeyValue(key=key, value=value) for key, value in diagnostic_values(values or {})
            ],
        )

    def _diagnostic(self, header, name, level, summary, values=None, topic='/diagnostics'):
        status = self._status(name, level, summary, values)
        self._publish(topic, DiagnosticArray(header=header, status=[status]))

    def _model(self, payload, header, _received_ns):
        self.joint_names = ['jaw' if name == 'mouth' else name for name in payload['joint_names']]
        self.beams = payload.get('tof_beams', [])
        self._diagnostic(
            header,
            'robot.model',
            DiagnosticStatus.OK,
            'Model geometry',
            payload,
            topic=STATUS_TOPICS['robot.model'],
        )

    def _robot_state(self, payload, header, _received_ns):
        header.frame_id = 'trunk_base'
        joints = payload.get('joints', [])
        if joints and len(joints) == len(self.joint_names):
            velocity = payload.get('velocities', [])
            self._publish(
                'joint_states',
                JointState(
                    header=Header(stamp=header.stamp),
                    name=self.joint_names,
                    position=joints,
                    velocity=velocity if len(velocity) == len(joints) else [],
                ),
            )
            targets, current, guards = (
                values if len(values) == len(joints) else []
                for values in (
                    payload.get('targets', []),
                    payload.get('currents_ma', []),
                    payload.get('impact_guard', []),
                )
            )
            if targets or current or guards:
                self._publish(
                    'joint_telemetry',
                    JointTelemetry(
                        header=Header(stamp=header.stamp),
                        name=self.joint_names,
                        target_position_rad=targets,
                        current_magnitude_amp=[ma / 1000.0 for ma in current],
                        impact_guard=[-1 if value is None else value for value in guards],
                    ),
                )

        imu = payload.get('imu')
        imu_msg = imu_message(header, imu) if imu else None
        if imu_msg is not None:
            self._publish('imu/data', imu_msg)

        transforms = []
        odom = payload.get('odom')
        if odom:
            transforms.extend(self._odometry(payload, odom, imu_msg, header.stamp))
        for sensor, pose in (payload.get('frames') or {}).items():
            if sensor not in SENSOR_FRAMES or not pose:
                continue
            orientation = quaternion(pose['quat'])
            if sensor == 'camera':
                if not self.video_meta:
                    continue
                # FK describes the upright optical axes. media.video rotates raw pixels clockwise.
                turn = math.radians(self.video_meta.get('rotate', 0))
                orientation = multiply_quaternions(orientation, yaw_quaternion(turn))
            transforms.append(
                self._transform(
                    header.stamp, 'trunk_base', SENSOR_FRAMES[sensor], pose['pos'], orientation
                )
            )
        if self.publish_tf and transforms:
            if self.tf is None:
                self.tf = TransformBroadcaster(self)
            self.tf.sendTransform(transforms)

        self._robot_status(payload, header)

    def _robot_status(self, payload, header):
        movement = payload.get('move') or {}
        for name in ('requested', 'applied'):
            if name in movement:
                vx, vy, vyaw = map(float, movement[name])
                twist = TwistStamped(header=header)
                twist.twist.linear.x, twist.twist.linear.y, twist.twist.angular.z = vx, vy, vyaw
                self._publish(f'motion/{name}', twist)

        safety = payload.get('safety')
        if safety is not None:
            flags = [name for name in ('fallen', 'limp', 'picked_up') if safety.get(name)]
            summary = ', '.join(flags) or 'OK'
            self._diagnostic(
                header,
                'safety',
                DiagnosticStatus.WARN if flags else DiagnosticStatus.OK,
                summary,
                safety,
                topic='robot/safety_status',
            )
            if 'gravity' in safety:
                gravity = Vector3Stamped(header=header)
                set_xyz(gravity.vector, [axis * 9.80665 for axis in safety['gravity']])
                self._publish('robot/gravity', gravity)

        # The control status also exposes source/limit reasons that TwistStamped cannot represent.
        control = {
            key: payload[key] for key in ('t', 't_ns', 'policy', 'head', 'loop') if key in payload
        }
        control.update({key: movement[key] for key in ('source', 'limited_by') if key in movement})
        if control:
            self._diagnostic(
                header,
                'control',
                DiagnosticStatus.OK,
                payload.get('policy', 'OK'),
                control,
                topic='robot/control_status',
            )
        hearing = payload.get('hearing')
        if hearing is not None:
            self._diagnostic(
                header, 'hearing', DiagnosticStatus.OK, 'Listening', hearing, topic='robot/hearing'
            )

        autonomous = payload.get('autonomous', False)
        statuses = [
            self._status(
                'autonomous',
                DiagnosticStatus.OK,
                'On' if autonomous else 'Off',
                {'enabled': autonomous},
            )
        ]
        statuses.extend(
            self._status(name, DiagnosticStatus.OK, 'Active', payload[name])
            for name in BEHAVIORS
            if payload.get(name) is not None
        )
        self._publish('robot/behavior_status', DiagnosticArray(header=header, status=statuses))

        if payload.get('skeleton'):
            poses = PoseArray(header=header)
            for entry in payload['skeleton']:
                pose = Pose()
                set_pose(pose, entry['pos'], quaternion(entry['quat']))
                poses.poses.append(pose)
            self._publish('robot/link_poses', poses)

    @staticmethod
    def _transform(stamp, parent, child, position, orientation):
        msg = TransformStamped(header=Header(stamp=stamp, frame_id=parent), child_frame_id=child)
        set_xyz(msg.transform.translation, position)
        set_quaternion(msg.transform.rotation, orientation)
        return msg

    def _odometry(self, payload, odom, imu, stamp):
        trunk = odom['position']
        yaw = odom['yaw']
        if imu is not None and imu.orientation_covariance[0] != -1.0:
            orientation = (
                imu.orientation.x,
                imu.orientation.y,
                imu.orientation.z,
                imu.orientation.w,
            )
        else:
            orientation = yaw_quaternion(yaw)
        position = base_position(trunk, orientation, TRUNK_HEIGHT)
        msg = Odometry(header=Header(stamp=stamp, frame_id='odom'), child_frame_id='base_link')
        set_pose(msg.pose.pose, position, orientation)
        # The rigid base and trunk share their axes. Contact odometry carries pose,
        # and the trunk gyro supplies angular velocity. Linear velocity is unavailable.
        for index, variance in enumerate((0.04, 0.04, 0.04, 0.1, 0.1, 0.25)):
            msg.pose.covariance[index * 7] = variance
            msg.twist.covariance[index * 7] = 1e6
        if imu is not None:
            msg.twist.twist.angular = imu.angular_velocity
            for index in (3, 4, 5):
                msg.twist.covariance[index * 7] = 0.1
        self._publish('odom', msg)

        transforms = []
        if self.publish_odom_tf:
            transforms.append(self._transform(stamp, 'odom', 'base_link', position, orientation))
        robot_time_ns = payload.get('t_ns', 0)
        self.odom_history.add(robot_time_ns, (trunk[0], trunk[1], yaw))
        if self.latest_map is not None:
            time_ns, map_pose = self.latest_map
            matching_odom = self.odom_history.at(time_ns)
            if matching_odom is not None:
                self.map_alignment = map_from_odom(map_pose, matching_odom)
                self.map_source_ns = time_ns
                self.latest_map = None
        if (
            self.publish_map_tf
            and self.map_alignment is not None
            and 0 <= robot_time_ns - self.map_source_ns <= 2_000_000_000
        ):
            x, y, angle = self.map_alignment
            transforms.append(
                self._transform(stamp, 'map', 'odom', (x, y, 0.0), yaw_quaternion(angle))
            )
        return transforms

    def _map_state(self, payload, header, _received_ns):
        lost = payload.get('lost')
        pose = payload.get('pose')
        if lost or pose is None:
            self._retire('localization/pose')
            self.latest_map = None
            self.map_alignment = None
        else:
            x, y, yaw = planar_pose(pose)
            if payload.get('t_ns'):
                self.latest_map = (payload['t_ns'], (x, y, yaw))
            msg = PoseStamped(header=Header(stamp=header.stamp, frame_id='map'))
            set_pose(msg.pose, (x, y, 0.0), yaw_quaternion(yaw))
            self._publish('localization/pose', msg)

        status = lost or ('Localized' if pose else 'Waiting for map pose')
        level = DiagnosticStatus.OK if pose and not lost else DiagnosticStatus.WARN
        self._diagnostic(
            header, 'localization', level, status, payload, topic='localization/state'
        )
        if status != self.localization_state:
            self.localization_state = status
            self._diagnostic(header, 'localization', level, status, payload)

    def _grid(self, payload, header, _received_ns):
        width, height = payload['width'], payload['height']
        if not width or not height or payload['res_m'] <= 0:
            self._retire('map')
            self._retire('map/keyframes')
            return
        msg = OccupancyGrid(header=Header(stamp=header.stamp, frame_id='map'))
        msg.info.resolution = payload['res_m']
        msg.info.width, msg.info.height = width, height
        x, y = payload['origin']
        set_pose(msg.info.origin, (x, y, 0.0), yaw_quaternion(0.0))
        msg.data = occupancy(payload['cells'], width, height)
        self._publish('map', msg)
        if 'keyframes' in payload:
            poses = PoseArray(header=msg.header)
            for keyframe in payload['keyframes']:
                x, y, yaw = planar_pose(keyframe)
                pose = Pose()
                set_pose(pose, (x, y, 0.0), yaw_quaternion(yaw))
                poses.poses.append(pose)
            self._publish('map/keyframes', poses)

    def _tof(self, payload, header, _received_ns):
        header.frame_id = 'tof_link'
        height, width = payload['rows'], payload['cols']
        status = payload['status']
        distances = payload['distance_mm']
        if len(status) != height * width or len(distances) != len(status):
            raise ValueError('ToF samples do not match dimensions')
        range_bytes = struct.pack(
            f'<{len(distances)}f', *(distance / 1000 for distance in distances)
        )
        self._publish(
            'tof/range_raw',
            Image(
                header=header,
                height=height,
                width=width,
                encoding='32FC1',
                step=4 * width,
                data=array('B', range_bytes),
            ),
        )
        self._publish(
            'tof/status',
            Image(
                header=header,
                height=height,
                width=width,
                encoding='mono8',
                step=width,
                data=array('B', status),
            ),
        )
        if self.beams:
            points = tof_points(distances, status, self.beams)
            self._publish(
                'tof/points',
                PointCloud2(
                    header=header,
                    height=height,
                    width=width,
                    fields=XYZ_FIELDS,
                    point_step=12,
                    row_step=12 * width,
                    is_dense=False,
                    data=array('B', points),
                ),
            )

    def _head_imu(self, payload, header, _received_ns):
        header.frame_id = 'head_imu_link'
        self._publish('head_imu/data', imu_message(header, payload))
        self._temperature('head_imu/temperature', header, payload.get('temp_c'))

    def _temperature(self, topic, header, value):
        if value is not None:
            self._publish(topic, Temperature(header=header, temperature=float(value)))

    def _health(self, payload, header, _received_ns):
        level = DiagnosticStatus.OK if payload['healthy'] else DiagnosticStatus.ERROR
        if level == DiagnosticStatus.ERROR and payload.get('degraded'):
            level = DiagnosticStatus.WARN
        summary = payload.get('reason') or ('Healthy' if payload['healthy'] else 'Unhealthy')
        self._diagnostic(header, 'robot.health', level, summary, payload)
        battery = payload.get('battery')
        if battery is not None:
            self._publish(
                'battery_state',
                BatteryState(
                    header=header,
                    voltage=float(battery['volts']),
                    present=True,
                    percentage=max(0.0, min(1.0, battery['percent'] / 100)),
                    temperature=math.nan,
                    current=math.nan,
                    charge=math.nan,
                    capacity=math.nan,
                    design_capacity=math.nan,
                ),
            )
        self._temperature('temperature/cpu', header, payload.get('cpu_temp_c'))
        self._temperature(
            'temperature/motor_max', header, (payload.get('motors') or {}).get('max_c')
        )

    def _component_status(self, payload):
        component = payload['component']
        phase = payload.get('phase') or 'Unknown'
        level = DiagnosticStatus.WARN if phase == 'rolling_back' else DiagnosticStatus.OK
        return self._status(f'update/{component}', level, phase, payload)

    def _update_progress(self, payload, header, _received_ns):
        self.update_progress[payload['component']] = self._component_status(payload)
        self._publish(
            'system/update_progress',
            DiagnosticArray(header=header, status=list(self.update_progress.values())),
        )

    def _video_info(self, payload, header, _received_ns):
        # The robot's resize notification may omit intrinsics. Retain them only for the same size.
        if (payload.get('width'), payload.get('height')) == (
            self.video_meta.get('width'),
            self.video_meta.get('height'),
        ):
            self.video_meta.update(payload)
        else:
            self.video_meta = payload
        self._diagnostic(
            header,
            'media.video',
            DiagnosticStatus.OK,
            'Stream geometry',
            self.video_meta,
            topic=STATUS_TOPICS['media.video'],
        )

    def _media(self):
        video = self.transport.sample('video')
        if video is not None:
            width, height, rgb, capture_ns = video
            received_ns = time.monotonic_ns()
            if abs(self.robot_clock.local(capture_ns, received_ns) - received_ns) > 10_000_000_000:
                capture_ns = 0
            header = self._header('camera_optical_frame', received_ns, capture_ns)
            self._publish(
                'camera/image_raw',
                Image(
                    header=header,
                    height=height,
                    width=width,
                    encoding='rgb8',
                    step=3 * width,
                    data=array('B', rgb),
                ),
            )
            optics = self.video_meta.get('intrinsics')
            if optics and (width, height) == (
                self.video_meta.get('width'),
                self.video_meta.get('height'),
            ):
                fx, fy, cx, cy = (float(optics[key]) for key in ('fx', 'fy', 'cx', 'cy'))
                info = CameraInfo(header=header, height=height, width=width)
                info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
                # OpenCV order: k1 k2 p1 p2 k3. The robot omits it when it has no lens model.
                info.distortion_model = 'plumb_bob'
                info.d = [float(term) for term in optics.get('distortion') or [0.0] * 5]
                info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
                info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 1.0, 0.0]
                self._publish('camera/camera_info', info)
            else:
                self._retire('camera/camera_info')
        for _ in range(12):
            audio = self.transport.sample('audio')
            if audio is None:
                break
            rate, channels, samples = audio
            self._publish(
                'audio',
                AudioFrame(
                    header=self._header('', time.monotonic_ns()),
                    sample_rate=rate,
                    channels=channels,
                    data=array('B', samples),
                ),
            )


def main():
    rclpy.init()
    node = None
    try:
        node = Bridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except (RuntimeError, ValueError) as error:
        raise SystemExit(str(error)) from error
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()
