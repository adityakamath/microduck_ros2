"""Adapt an external Steam Deck Joy stream to Microduck modes and joy_teleop."""

from functools import partial
import math
import time

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from .pad import HeldButton, pad_targets

HEAD = ['neck_pitch', 'head_pitch', 'head_yaw', 'head_roll']
# The filtered Joy layout is the contract with joy_teleop.yaml.
MAPPED_BUTTONS = ('a', 'b', 'x', 'y', 'lb', 'rb', 'arm')
MODES = {'left': 'drive', 'up': 'head', 'right': 'head_drive', 'down': 'body'}
HOLDS = {'start': (1.5,), 'select': (2.0, 4.0), 'home': (1.0,)}


class SteamDeck(Node):

    def __init__(self):
        super().__init__('microduck_steam_deck')
        self.axis = {
            name: self.declare_parameter(f'axis.{name}', index).value
            for index, name in enumerate(('lx', 'ly', 'rx', 'ry', 'lt', 'rt'))
        }
        defaults = {
            'a': 0,
            'b': 1,
            'x': 2,
            'y': 3,
            'select': 4,
            'home': 5,
            'start': 6,
            'arm': 7,
            'drive': 8,
            'lb': 9,
            'rb': 10,
            'up': 11,
            'down': 12,
            'left': 13,
            'right': 14,
        }
        self.button = {
            name: self.declare_parameter(f'button.{name}', index).value
            for name, index in defaults.items()
        }
        self.hat_x = self.declare_parameter('axis.dpad_x', -1).value
        self.hat_y = self.declare_parameter('axis.dpad_y', -1).value
        self.trigger_released = self.declare_parameter('trigger.released', 0.0).value
        self.trigger_pressed = self.declare_parameter('trigger.pressed', -1.0).value
        if (
            any(index < 0 for index in self.axis.values())
            or self.trigger_pressed == self.trigger_released
        ):
            raise ValueError(
                'stick and trigger axes need valid indices and distinct trigger endpoints'
            )

        self.mapped = self.create_publisher(Joy, 'teleop/mapped_joy', 1)
        self.joints = self.create_publisher(JointTrajectory, 'control/joint_targets', 1)
        self.body = self.create_publisher(PoseStamped, 'control/body_offset', 1)
        self.sound = self.create_publisher(Bool, 'control/wheee', 1)
        self.robot_clients = {
            name: self.create_client(Trigger, f'robot/{name}')
            for name in (
                'init',
                'toggle_policy',
                'rest',
                'shutdown',
                'chirp',
                'flashlight_toggle',
            )
        }
        self.stop = self.create_client(Trigger, 'control/stop')
        self.enable = self.create_client(SetBool, 'robot/enable')
        self.mode = 'drive'
        self.last = None
        self.previous = set()
        self.blocked = set()
        self.holds = {name: HeldButton() for name in HOLDS}
        self.homed = False
        self.head_sent = None
        self.head_at = None
        self.driving = False
        self.body_sent = False
        self.mouth = None
        self.wheee = False
        self.chirp = False
        joy_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Joy, 'joy', self._joy, joy_qos)
        self.create_timer(0.05, self._watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _call(self, client, request, on_success=None):
        if not client.service_is_ready():
            self.get_logger().warning(
                f'{client.srv_name} is unavailable', throttle_duration_sec=2.0
            )
            return
        client.call_async(request).add_done_callback(
            partial(self._result, client.srv_name, on_success)
        )

    def _result(self, name, on_success, future):
        try:
            result = future.result()
        except Exception as error:
            self.get_logger().warning(f'{name} failed: {error}')
            return
        if not result.success:
            self.get_logger().warning(f'{name} refused: {result.message}')
        elif on_success is not None:
            on_success()

    def _trigger(self, name, on_success=None):
        self._call(self.robot_clients[name], Trigger.Request(), on_success)

    def _init(self):
        self._trigger('init', lambda: setattr(self, 'homed', True))

    def _park(self, name):
        self._call(self.stop, Trigger.Request())
        self.homed = False
        self._trigger(name)

    def _home(self):
        self._call(self.stop, Trigger.Request())
        self.mode = 'drive'
        self._call(self.enable, SetBool.Request(data=False), self._init)

    def _watchdog(self):
        if self.last is not None and time.monotonic() - self.last >= 0.25:
            self._publish_sticks((), (), False)
            self._mouth(0.0, 0.0)
            self.last = None
            self.homed = False
            self.mode = 'drive'
            self.holds = {name: HeldButton() for name in HOLDS}

    def _axis(self, message, index):
        return (
            max(-1.0, min(1.0, float(message.axes[index])))
            if 0 <= index < len(message.axes)
            else 0.0
        )

    def _joy(self, message):
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        age = self.get_clock().now().nanoseconds - stamp
        if not stamp or not -50_000_000 <= age < 250_000_000:
            return
        if len(message.axes) <= max(self.axis.values()) or not all(
            math.isfinite(value) for value in message.axes
        ):
            return
        now = time.monotonic()
        self._watchdog()
        down = {
            name
            for name, index in self.button.items()
            if 0 <= index < len(message.buttons) and message.buttons[index]
        }
        if self.hat_x >= 0:
            x = self._axis(message, self.hat_x)
            down -= {'left', 'right'}
            if abs(x) > 0.5:
                down.add('left' if x > 0 else 'right')
        if self.hat_y >= 0:
            y = self._axis(message, self.hat_y)
            down -= {'up', 'down'}
            if abs(y) > 0.5:
                down.add('up' if y > 0 else 'down')
        if self.last is None:
            self.blocked = down.copy()
        self.blocked.intersection_update(down)
        down -= self.blocked
        self.last = now
        for button in ('left', 'up', 'right', 'down'):
            if button in down - self.previous:
                self.mode = MODES[button]
        self.previous = down
        for name, button in self.holds.items():
            tap, reached = button.update(name in down, now, HOLDS[name])
            if name == 'start' and reached:
                self._home()
            elif name == 'start' and tap:
                if self.homed:
                    self._trigger('toggle_policy')
                else:
                    self._init()
            elif name == 'select':
                for stage in reached:
                    self._park(('rest', 'shutdown')[stage])
            elif name == 'home' and tap:
                self._trigger('flashlight_toggle')

        values = tuple(self._axis(message, self.axis[name]) for name in ('lx', 'ly', 'rx', 'ry'))
        self._publish_sticks(
            values, down, 'drive' in down and 'select' not in down and 'start' not in down
        )
        lt, rt = (self._axis(message, self.axis[name]) for name in ('lt', 'rt'))
        span = self.trigger_pressed - self.trigger_released
        self._mouth(
            *[max(0.0, min(1.0, (value - self.trigger_released) / span)) for value in (lt, rt)]
        )

    def _header(self, message):
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'trunk_base'

    def _joint_target(self, names, values):
        message = JointTrajectory(
            joint_names=names, points=[JointTrajectoryPoint(positions=list(values))]
        )
        self._header(message)
        self.joints.publish(message)

    def _publish_sticks(self, values, down, drive):
        movement, head, body = (
            pad_targets(self.mode, *values) if drive else ((0.0, 0.0, 0.0), None, None)
        )
        released = self.driving and not drive
        self.driving = drive
        message = Joy(
            axes=list(movement),
            buttons=[int(drive), *(int(name in down) for name in MAPPED_BUTTONS), int(released)],
        )
        self._header(message)
        self.mapped.publish(message)
        now = time.monotonic()
        if head is not None:
            step = 10.0 * min(0.1, now - self.head_at) if self.head_at is not None else 0.0
            previous = self.head_sent or (0.0, 0.0, 0.0, 0.0)
            head = tuple(
                old + max(-step, min(step, target - old)) for old, target in zip(previous, head)
            )
            self._joint_target(HEAD, head)
        elif self.head_sent is not None:
            self._joint_target(HEAD, (0.0, 0.0, 0.0, 0.0))
        self.head_at = now if head is not None else None
        if body is not None or self.body_sent:
            z, roll = body if body is not None else (0.0, 0.0)
            pose = PoseStamped()
            self._header(pose)
            pose.pose.position.z = z
            pose.pose.orientation.x = math.sin(roll / 2)
            pose.pose.orientation.w = math.cos(roll / 2)
            self.body.publish(pose)
        self.head_sent = head
        self.body_sent = body is not None

    def _mouth(self, left, right):
        opening = max(left, right)
        if opening != self.mouth:
            self._joint_target(['jaw'], [math.radians(-5.0 + 35.0 * opening)])
            self.mouth = opening
        if right >= 0.3 and not self.chirp:
            self._trigger('chirp')
        self.chirp = right >= 0.3
        held = left >= 0.3
        if held or self.wheee:
            self.sound.publish(Bool(data=held))
        self.wheee = held


def main():
    rclpy.init()
    node = None
    try:
        node = SteamDeck()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
