"""Save map-frame poses and send named destinations through standard Nav2 actions."""

import argparse
import math
import os
from pathlib import Path
import tempfile
import time

from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowWaypoints, NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
import yaml


def read_places(path, map_id, create=False):
    if create and not path.exists():
        return {'map_id': map_id, 'places': {}, 'routes': {}}
    with path.open(encoding='utf-8') as file:
        data = yaml.safe_load(file)
    if not isinstance(data, dict) or data.get('map_id') != map_id:
        raise ValueError(f'{path} does not belong to map {map_id!r}')
    if not all(isinstance(data.get(key), dict) for key in ('places', 'routes')):
        raise ValueError(f'{path} must contain places and routes mappings')
    return data


def write_places(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        mode='w', encoding='utf-8', dir=path.parent, delete=False
    ) as file:
        temporary = Path(file.name)
        try:
            yaml.safe_dump(data, file, sort_keys=False)
            file.close()
            os.replace(temporary, path)
        finally:
            temporary.unlink(missing_ok=True)


def named_pose(data, name):
    try:
        x, y, yaw = map(float, data['places'][name])
    except KeyError as error:
        raise ValueError(f'Unknown place {name!r}') from error
    except (ValueError, TypeError) as error:
        raise ValueError(f'Place {name!r} must contain x, y and yaw') from error
    if not all(map(math.isfinite, (x, y, yaw))):
        raise ValueError(f'Place {name!r} must contain finite values')
    return x, y, yaw


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


class PlacesClient(Node):

    def __init__(self):
        super().__init__('microduck_places')
        self.pose = None
        self.localized = None
        self.create_subscription(PoseStamped, 'localization/pose', self._pose, 1)
        self.create_subscription(DiagnosticArray, 'localization/state', self._status, 1)

    def _pose(self, message):
        if message.header.frame_id == 'map':
            self.pose = message

    def _status(self, message):
        self.localized = (
            stamp_ns(message.header)
            if any(
                status.name == 'microduck/localization' and status.level == DiagnosticStatus.OK
                for status in message.status
            )
            else None
        )

    def fresh_pose(self):
        deadline = time.monotonic() + 5.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.pose is None or self.localized != stamp_ns(self.pose.header):
                continue
            age = self.get_clock().now().nanoseconds - self.localized
            if -100_000_000 <= age < 1_000_000_000:
                return self.pose.pose
        raise RuntimeError('No fresh localized pose in the map frame')

    def navigate(self, poses, route):
        action_type, action_name = (
            (FollowWaypoints, 'follow_waypoints')
            if route
            else (NavigateToPose, 'navigate_to_pose')
        )
        client = ActionClient(self, action_type, action_name)
        if not client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError(f'Nav2 action {action_name} is unavailable')
        goal = action_type.Goal()
        if route:
            goal.poses = poses
        else:
            goal.pose = poses[0]
        goal_handle = None
        try:
            sent = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, sent, timeout_sec=5.0)
            if not sent.done():
                raise RuntimeError('Nav2 did not acknowledge the goal')
            goal_handle = sent.result()
            if not goal_handle.accepted:
                raise RuntimeError('Nav2 rejected the goal')
            print(f'Nav2 accepted {action_name}', flush=True)
            result = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, result)
            if not result.done():
                raise RuntimeError('ROS shut down before Nav2 returned a result')
            response = result.result()
            if response.status != GoalStatus.STATUS_SUCCEEDED:
                reason = getattr(response.result, 'error_msg', '')
                raise RuntimeError(reason or f'Nav2 ended with action status {response.status}')
            if route and response.result.missed_waypoints:
                raise RuntimeError(
                    f'Nav2 missed {len(response.result.missed_waypoints)} waypoint(s)'
                )
            print('Navigation completed')
        except KeyboardInterrupt:
            if goal_handle is not None and goal_handle.accepted and rclpy.ok():
                cancellation = goal_handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self, cancellation, timeout_sec=2.0)
            raise


def parse_args(arguments):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--file', type=Path, required=True, help='Local YAML file for this map')
    parser.add_argument(
        '--map-id', required=True, help='Operator-assigned label for the onboard map'
    )
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('list')
    for command in ('save', 'go', 'route', 'follow'):
        subparser = commands.add_parser(command)
        subparser.add_argument('name')
        if command == 'route':
            subparser.add_argument('places', nargs='+')
    return parser.parse_args(arguments)


def run(args, ros_args):
    data = read_places(args.file, args.map_id, create=args.command == 'save')
    if args.command == 'list':
        print(yaml.safe_dump(data, sort_keys=False), end='')
        return
    if args.command == 'route':
        for name in args.places:
            named_pose(data, name)
        data['routes'][args.name] = args.places
        write_places(args.file, data)
        return

    route = args.command == 'follow'
    if route and args.name not in data['routes']:
        raise ValueError(f'Unknown route {args.name!r}')
    names = data['routes'][args.name] if route else [args.name]
    if (
        not isinstance(names, list)
        or not names
        or not all(isinstance(name, str) for name in names)
    ):
        raise ValueError('A route must contain an ordered list of place names')
    destinations = [named_pose(data, name) for name in names] if args.command != 'save' else []

    # Leave SIGINT to Python so a running command can cancel its own action goal.
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = PlacesClient()
    try:
        current = node.fresh_pose()
        if args.command == 'save':
            q = current.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            data['places'][args.name] = [current.position.x, current.position.y, yaw]
            write_places(args.file, data)
            print(f'Saved {args.name!r} in {args.map_id!r}')
            return

        stamp = node.get_clock().now().to_msg()
        poses = []
        for x, y, yaw in destinations:
            pose = PoseStamped()
            pose.header.stamp, pose.header.frame_id = stamp, 'map'
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            poses.append(pose)
        node.navigate(poses, route)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    import sys

    argv = sys.argv
    try:
        run(parse_args(remove_ros_args(argv)[1:]), argv)
    except (OSError, ValueError, RuntimeError, yaml.YAMLError) as error:
        raise SystemExit(str(error)) from error
    except (KeyboardInterrupt, ExternalShutdownException):
        raise SystemExit(130)
