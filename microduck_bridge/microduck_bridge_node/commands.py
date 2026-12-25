"""Map standard ROS motion commands to Microduck's intent protocol."""

from functools import partial
import math
import re
import time

from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory

from .conversions import joint_intent, pose_intent


class Commands:

    def __init__(self, bridge):
        self.bridge = bridge
        self.service_group = ReentrantCallbackGroup()
        self.skill_services = {}
        self.active_skills = set()
        self.subscriptions = {}
        self.inputs = (
            ('cmd_vel', TwistStamped, self.velocity),
            ('control/joint_targets', JointTrajectory, self.joints),
            ('control/look_at', PointStamped, self.look),
            ('control/body_offset', PoseStamped, self.pose),
            ('control/wheee', Bool, self.wheee),
        )
        self.command_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        bridge.create_service(
            SetBool, 'robot/enable', self.enable, callback_group=self.service_group
        )
        for action in ('stop', 'init', 'relax', 'rest', 'shutdown'):
            bridge.create_service(
                Trigger,
                f'robot/{action}',
                partial(self.trigger, f'robot.{action}'),
                callback_group=self.service_group,
            )

        for name, method, params in (
            ('toggle_policy', 'robot.enable', {'on': False, 'toggle': True}),
            ('flashlight_toggle', 'robot.flashlight', {'toggle': True}),
            ('chirp', 'robot.sound', {'tag': 'chirp'}),
        ):
            bridge.create_service(
                Trigger,
                f'robot/{name}',
                partial(self.trigger, method, params=params),
                callback_group=self.service_group,
            )

    def refresh_subscriptions(self):
        for topic, message, callback in self.inputs:
            resolved = self.bridge.resolve_topic_name(topic)
            package = message.__module__.split('.')[0]
            ros_type = f'{package}/msg/{message.__name__}'
            available = any(
                info.topic_type == ros_type
                for info in self.bridge.get_publishers_info_by_topic(resolved)
            )
            if available and topic not in self.subscriptions:
                self.subscriptions[topic] = self.bridge.create_subscription(
                    message, topic, callback, self.command_qos
                )
            elif not available and topic in self.subscriptions:
                self.bridge.destroy_subscription(self.subscriptions.pop(topic))

    def wheee(self, message):
        if self.ready():
            self.notify('robot.sound', {'tag': 'wheee', 'hold': message.data})

    def update_skills(self, names):
        names = {name for name in names if re.fullmatch(r'[a-zA-Z_][a-zA-Z0-9_]*', name)}
        self.active_skills = names
        for name in self.skill_services.keys() - names:
            self.bridge.destroy_service(self.skill_services.pop(name))
        for name in names - self.skill_services.keys():
            self.skill_services[name] = self.bridge.create_service(
                Trigger,
                f'robot/skills/{name}',
                partial(self.trigger, 'robot.do', params={'skill': name}),
                callback_group=self.service_group,
            )

    def ready(self):
        bridge = self.bridge
        return bool(
            bridge.transport
            and bridge.transport.ready
            and bridge.command_session_start_ns is not None
        )

    def fresh(self, header, require_state=True):
        bridge = self.bridge
        if not self.ready() or header.frame_id != 'trunk_base':
            return False
        stamp = header.stamp.sec * 1_000_000_000 + header.stamp.nanosec
        age = bridge.get_clock().now().nanoseconds - stamp
        if stamp <= 0 or stamp < bridge.command_session_start_ns or not 0 <= age < 250_000_000:
            return False
        return not require_state or (
            bridge.last_state is not None and time.monotonic_ns() - bridge.last_state < 500_000_000
        )

    def notify(self, method, params):
        self.bridge._send_json({'jsonrpc': '2.0', 'method': method, 'params': params})

    def velocity(self, command):
        linear, angular = command.twist.linear, command.twist.angular
        if any((linear.z, angular.x, angular.y)):
            return
        velocity = {'vx': linear.x, 'vy': linear.y, 'vyaw': angular.z}
        if all(math.isfinite(value) for value in velocity.values()) and self.fresh(
            command.header, require_state=any(velocity.values())
        ):
            self.notify('robot.move', velocity)

    def joints(self, command):
        if not self.fresh(command.header) or len(command.points) != 1:
            return
        try:
            method, params = joint_intent(command.joint_names, command.points[0])
        except ValueError as error:
            self.bridge.get_logger().warning(str(error), throttle_duration_sec=2.0)
            return
        self.notify(method, params)

    def look(self, command):
        params = {'x': command.point.x, 'y': command.point.y, 'z': command.point.z}
        if self.fresh(command.header) and all(math.isfinite(value) for value in params.values()):
            self.bridge._request('robot.look', params)

    def pose(self, command):
        if not self.fresh(command.header):
            return
        try:
            params = pose_intent(command.pose.position, command.pose.orientation)
        except ValueError as error:
            self.bridge.get_logger().warning(str(error), throttle_duration_sec=2.0)
            return
        self.notify('robot.pose', params)

    async def enable(self, request, response):
        return await self.trigger('robot.enable', request, response, {'on': request.data})

    async def trigger(self, method, _request, response, params=None):
        if not self.ready():
            response.success, response.message = False, 'Microduck control channel is unavailable'
            return response
        if method == 'robot.do' and params['skill'] not in self.active_skills:
            response.success, response.message = False, 'Microduck has not advertised this skill'
            return response
        response.success, response.message = await self.bridge.command_rpc(method, params)
        return response
