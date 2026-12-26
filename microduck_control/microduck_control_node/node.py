"""Forward fresh ROS velocity commands when explicitly armed."""

import math
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from std_srvs.srv import SetBool, Trigger

from .motion import planar_velocity, walkable


class MotionGate(Node):

    def __init__(self):
        super().__init__('microduck_motion_gate')
        self.source = self.declare_parameter('source', 'teleop').value
        if self.source not in ('teleop', 'navigation'):
            raise ValueError('source must be teleop or navigation')
        self.limits = tuple(
            self.declare_parameter(name, default).value
            for name, default in (('max_vx', 0.4), ('max_vy', 0.3), ('max_yaw_rate', 1.0))
        )
        self.command_timeout = self.declare_parameter('command_timeout', 0.25).value
        if not all(math.isfinite(limit) and limit >= 0.0 for limit in self.limits):
            raise ValueError('velocity limits must be finite and nonnegative')
        if not 0.0 < self.command_timeout <= 0.25:
            raise ValueError('command_timeout must be positive and at most 0.25 seconds')
        self.command_timeout_ns = int(self.command_timeout * 1e9)
        self.safety_ns = None
        self.safety_ok = False
        self.localization_stamp = None
        self.armed_at = None
        self.last_motion_at = None
        self.walk_started_ns = None

        self.output = self.create_publisher(TwistStamped, 'control/cmd_vel', 1)
        self.status = self.create_publisher(
            DiagnosticArray,
            'control/state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.last_status = None
        self._report('Waiting for arm request')
        self.create_subscription(TwistStamped, f'cmd_vel/{self.source}', self._receive, 1)
        self.create_subscription(
            DiagnosticArray, 'robot/safety_status', self._safety, qos_profile_sensor_data
        )
        if self.source == 'navigation':
            self.create_subscription(DiagnosticArray, 'localization/state', self._localization, 1)
        self.create_service(SetBool, 'control/arm', self._arm)
        self.create_service(Trigger, 'control/stop', self._stop)
        self.create_timer(0.025, self._watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _report(self, reason, warning=False):
        armed = self.armed_at is not None
        moving = self.last_motion_at is not None
        state = (armed, moving, reason, warning)
        if state == self.last_status:
            return
        self.last_status = state
        message = DiagnosticArray()
        message.header.stamp = self.get_clock().now().to_msg()
        message.status = [
            DiagnosticStatus(
                name='microduck/motion_gate',
                level=DiagnosticStatus.WARN if warning else DiagnosticStatus.OK,
                message=reason,
                values=[
                    KeyValue(key='source', value=self.source),
                    KeyValue(key='armed', value=str(armed).lower()),
                    KeyValue(key='forwarding_nonzero', value=str(moving).lower()),
                ],
            )
        ]
        self.status.publish(message)

    def _safety(self, message):
        status = next(
            (entry for entry in message.status if entry.name == 'microduck/safety'), None
        )
        self.safety_ok = status is not None and status.level == DiagnosticStatus.OK
        self.safety_ns = time.monotonic_ns()
        self._watchdog()

    def _localization(self, message):
        status = next(
            (entry for entry in message.status if entry.name == 'microduck/localization'), None
        )
        self.localization_stamp = (
            Time.from_msg(message.header.stamp).nanoseconds
            if status is not None and status.level == DiagnosticStatus.OK
            else None
        )
        self._watchdog()

    def _interlock(self, steady_now, ros_now):
        if (
            not self.safety_ok
            or self.safety_ns is None
            or steady_now - self.safety_ns >= 500_000_000
        ):
            return 'Robot safety state is unavailable or reports fallen, limp, or picked up'
        if self.source == 'navigation' and (
            self.localization_stamp is None
            or not -100_000_000 <= ros_now - self.localization_stamp < 1_000_000_000
        ):
            return 'Navigation requires a fresh localized pose'
        return None

    def _arm(self, request, response):
        if not request.data:
            self._disarm('Disarmed by request')
            response.success, response.message = True, 'Motion disarmed'
            return response
        ros_now = self.get_clock().now().nanoseconds
        reason = self._interlock(time.monotonic_ns(), ros_now)
        if reason:
            self._report(reason, warning=True)
            response.success, response.message = False, reason
            return response
        if self.armed_at is None:
            self.armed_at = ros_now
            self._report('Armed, waiting for velocity')
        response.success, response.message = True, f'Armed for {self.source}'
        return response

    def _stop(self, _request, response):
        self._disarm('Stop requested')
        response.success, response.message = True, 'Stopped and disarmed the ROS motion gate'
        return response

    def _disarm(self, reason, warning=False):
        self.armed_at = None
        self._zero()
        self._report(reason, warning)

    def _zero(self):
        self.last_motion_at = None
        self.walk_started_ns = None
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = 'trunk_base'
        self.output.publish(command)

    def _receive(self, command):
        if self.armed_at is None:
            return
        steady_now = time.monotonic_ns()
        ros_now = self.get_clock().now().nanoseconds
        reason = self._interlock(steady_now, ros_now)
        if reason:
            self._disarm(reason, warning=True)
            return
        stamp = command.header.stamp.sec * 1_000_000_000 + command.header.stamp.nanosec
        if stamp <= self.armed_at or not 0 <= ros_now - stamp < self.command_timeout_ns:
            self._report('Rejected a stale or future-dated command', warning=True)
            return
        if command.header.frame_id not in ('', 'base_link', 'trunk_base'):
            self._report('Rejected a command with an unsupported frame', warning=True)
            return
        values = planar_velocity(command.twist, self.limits)
        if values is None:
            self._report('Rejected a non-finite or non-planar command', warning=True)
            return
        if self.source == 'navigation':
            # Nav2 has no gait floor of its own; the robot's autonomy applies one.
            vx, vy, yaw = values
            if vx <= 0.01:
                self.walk_started_ns = None
            elif self.walk_started_ns is None:
                self.walk_started_ns = steady_now
            walking_s = (steady_now - (self.walk_started_ns or steady_now)) / 1e9
            values = (walkable(vx, walking_s, self.limits[0]), vy, yaw)
        command.header.frame_id = 'trunk_base'
        command.twist.linear.x, command.twist.linear.y, command.twist.angular.z = values
        # Preserve the producer stamp. Forward each command once so a dead publisher cannot
        # leave the robot's movement watchdog re-armed by a cached nonzero command.
        self.output.publish(command)
        self.last_motion_at = steady_now if any(values) else None
        self._report(
            'Forwarding velocity' if self.last_motion_at is not None else 'Zero velocity requested'
        )

    def _watchdog(self):
        if self.armed_at is None:
            return
        steady_now = time.monotonic_ns()
        reason = self._interlock(steady_now, self.get_clock().now().nanoseconds)
        if reason:
            self.get_logger().warning(f'{reason}. Motion disarmed.')
            self._disarm(reason, warning=True)
        elif (
            self.last_motion_at is not None
            and steady_now - self.last_motion_at >= self.command_timeout_ns
        ):
            self._zero()
            self._report('Input expired, sent zero velocity', warning=True)


def main():
    rclpy.init()
    node = None
    try:
        node = MotionGate()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
