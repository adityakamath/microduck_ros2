"""Check the ROS side of a Microduck session without issuing robot commands."""

import argparse
import sys
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, Joy, PointCloud2
from tf2_ros import Buffer, TransformListener


class Readiness(Node):

    def __init__(self):
        super().__init__('microduck_readiness')
        self.seen = {}
        # A late check can receive the current map and live streams from the lazy bridge.
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        streams = (
            ('joints', JointState, 'joint_states', qos_profile_sensor_data),
            ('odometry', Odometry, 'odom', qos_profile_sensor_data),
            ('safety', DiagnosticArray, 'robot/safety_status', qos_profile_sensor_data),
            ('localization', DiagnosticArray, 'localization/state', 1),
            ('map', OccupancyGrid, 'map', map_qos),
            ('camera', Image, 'camera/image_raw', qos_profile_sensor_data),
            ('camera_info', CameraInfo, 'camera/camera_info', qos_profile_sensor_data),
            ('tof', PointCloud2, 'tof/points', qos_profile_sensor_data),
            ('head_imu', Imu, 'head_imu/data', qos_profile_sensor_data),
            ('joy', Joy, 'joy', qos_profile_sensor_data),
        )
        for name, message, topic, qos in streams:
            self.create_subscription(message, topic, self._receiver(name), qos)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

    def _receiver(self, name):
        def receive(message):
            self.seen[name] = (time.monotonic(), message)

        return receive

    def _recent(self, name, timeout):
        sample = self.seen.get(name)
        return sample[1] if sample and time.monotonic() - sample[0] < timeout else None

    def _diagnostic(self, name, component, timeout):
        message = self._recent(name, timeout)
        if message is not None:
            stamp = message.header.stamp
            age = self.get_clock().now().nanoseconds - (stamp.sec * 1_000_000_000 + stamp.nanosec)
            if -100_000_000 <= age < int(timeout * 1e9):
                for status in message.status:
                    if status.name == f'microduck/{component}':
                        return status.level == DiagnosticStatus.OK, status.message
        return False, 'no fresh status'

    def report(self):
        navigation_map = self.seen.get('map')
        joy = self._recent('joy', 1.0)
        return {
            'joints': (self._recent('joints', 1.0) is not None, 'joint_states'),
            'odometry': (self._recent('odometry', 1.0) is not None, 'odom'),
            'safety': self._diagnostic('safety', 'safety', 0.5),
            'localization': self._diagnostic('localization', 'localization', 1.0),
            'map': (
                bool(
                    navigation_map
                    and navigation_map[1].info.width
                    and navigation_map[1].info.height
                ),
                'map',
            ),
            'map_tf': (self.tf.can_transform('map', 'base_link', Time()), 'map → base_link'),
            'camera': (self._recent('camera', 2.0) is not None, 'camera/image_raw'),
            'camera_info': (self._recent('camera_info', 2.0) is not None, 'camera/camera_info'),
            'tof': (self._recent('tof', 1.0) is not None, 'tof/points'),
            'head_imu': (self._recent('head_imu', 1.0) is not None, 'head_imu/data'),
            'joy': (
                joy is not None,
                'joy' if joy is None else f'{len(joy.axes)} axes, {len(joy.buttons)} buttons',
            ),
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--profile', choices=('observe', 'teleop', 'navigation'), default='observe'
    )
    parser.add_argument('--wait', type=float, default=5.0, help='Seconds to sample the ROS graph')
    parser.add_argument('--require-joy', action='store_true')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not 0 < args.wait <= 60:
        parser.error('--wait must be greater than zero and at most 60 seconds')
    required = {'joints', 'odometry'}
    if args.profile in ('teleop', 'navigation'):
        required.add('safety')
    if args.profile == 'navigation':
        required.update(('localization', 'map', 'map_tf', 'tof'))
    if args.require_joy:
        required.add('joy')
    rclpy.init()
    node = Readiness()
    try:
        until = time.monotonic() + args.wait
        while rclpy.ok() and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=min(0.1, max(0.0, until - time.monotonic())))
        report = node.report()
        for name, (available, detail) in report.items():
            state = 'OK' if available else 'MISSING' if name in required else 'optional'
            print(f'{state:8} {name:14} {detail}')
        if any(not report[name][0] for name in required):
            raise SystemExit(1)
    except (KeyboardInterrupt, ExternalShutdownException):
        raise SystemExit(130)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
