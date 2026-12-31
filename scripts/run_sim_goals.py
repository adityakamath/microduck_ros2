#!/usr/bin/env python3
"""
Send short Nav2 goals to a simulated duck and keep the evidence for each one.

Start the external simulator and navigation bringup first. This arms the motion
gate and drives, so use it only with a simulated duck.
"""

import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import time


def cell(grid, x, y):
    """Occupancy at a world point, or None outside the grid."""
    i = math.floor((x - grid['x']) / grid['resolution'])
    j = math.floor((y - grid['y']) / grid['resolution'])
    if not (0 <= i < grid['width'] and 0 <= j < grid['height']):
        return None
    return grid['data'][j * grid['width'] + i]


def clear(grid, x, y, radius):
    """Return whether every cell within radius is observed free floor."""
    step = grid['resolution']
    n = int(radius / step)
    return all(
        cell(grid, x + i * step, y + j * step) == 0
        for i in range(-n, n + 1) for j in range(-n, n + 1)
        if i * i + j * j <= n * n
    )


def pick_goal(grid, pose, turn=0.0):
    """Return a free (x, y, yaw) near the duck, preferring the direction heading + turn."""
    x, y, yaw = pose
    for distance in (0.6, 0.5, 0.4, 0.3):
        for offset in (0, .5, -.5, 1.0, -1.0, 1.6, -1.6, 2.4, -2.4, math.pi):
            heading = yaw + turn + offset
            goal = (x + distance * math.cos(heading), y + distance * math.sin(heading))
            middle = (x + distance / 2 * math.cos(heading), y + distance / 2 * math.sin(heading))
            if clear(grid, *goal, 0.2) and clear(grid, *middle, 0.15):
                return (*goal, heading)
    return None


def nearest_lethal(grid, pose, limit=0.6):
    """Lethal cells near the duck as (forward, left) metres, nearest first."""
    x, y, yaw = pose
    found = []
    for index, value in enumerate(grid['data']):
        if value < 100:
            continue
        j, i = divmod(index, grid['width'])
        dx = grid['x'] + (i + 0.5) * grid['resolution'] - x
        dy = grid['y'] + (j + 0.5) * grid['resolution'] - y
        if math.hypot(dx, dy) <= limit:
            found.append((round(math.cos(yaw) * dx + math.sin(yaw) * dy, 3),
                          round(-math.sin(yaw) * dx + math.cos(yaw) * dy, 3)))
    return sorted(found, key=lambda p: math.hypot(*p))


def self_check():
    free = {'x': -1.0, 'y': -1.0, 'resolution': 0.05, 'width': 40, 'height': 40,
            'data': [0] * 1600}
    gx, gy, _ = pick_goal(free, (0.0, 0.0, 0.0))
    assert math.isclose(gx, 0.6) and math.isclose(gy, 0.0, abs_tol=1e-9)
    assert pick_goal(dict(free, data=[-1] * 1600), (0.0, 0.0, 0.0)) is None
    wall = dict(free, data=list(free['data']))
    wall['data'][20 * 40 + 26] = 100  # 0.3 m ahead of the origin
    forward, left = nearest_lethal(wall, (0.0, 0.0, 0.0))[0]
    assert math.isclose(forward, 0.325, abs_tol=1e-3) and abs(left) < 0.05
    facing_left = nearest_lethal(wall, (0.0, 0.0, math.pi / 2))[0]
    assert facing_left[1] < -0.3, 'an obstacle on +x is to the right when facing +y'
    print('PASS: goal choice and obstacle frame')


def run(args):
    # ROS is imported here so that --self-check needs only Python.
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import TwistStamped
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import OccupancyGrid
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_srvs.srv import SetBool
    from tf2_ros import Buffer, TransformException, TransformListener

    args.out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('run_sim_goals')
    buffer = Buffer()
    TransformListener(buffer, node)
    latest = {}

    def keep(name):
        return lambda msg: latest.__setitem__(name, msg)

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, 'map', keep('map'), latched)
    node.create_subscription(OccupancyGrid, 'local_costmap/costmap', keep('local'), latched)
    node.create_subscription(PointCloud2, 'tof/points', keep('tof'), qos_profile_sensor_data)
    commands = ('cmd_vel/nav_unfiltered', 'cmd_vel/navigation', 'control/cmd_vel')
    for topic in commands:
        node.create_subscription(TwistStamped, topic, keep(topic), qos_profile_sensor_data)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def wait(done, what, seconds=30.0):
        end = time.monotonic() + seconds
        while not done():
            if time.monotonic() > end:
                raise SystemExit(f'Timed out waiting for {what}')
            rclpy.spin_once(node, timeout_sec=0.05)

    def planar(target, source):
        t = buffer.lookup_transform(target, source, Time()).transform
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        return t.translation.x, t.translation.y, yaw

    def have_pose():
        try:
            planar('map', 'base_link')
            planar('odom', 'base_link')
        except TransformException:
            return False
        return True

    def grid_of(msg):
        info = msg.info
        return {'x': info.origin.position.x, 'y': info.origin.position.y,
                'resolution': info.resolution, 'width': info.width, 'height': info.height,
                'data': list(msg.data)}

    def velocities():
        return {name: [round(latest[name].twist.linear.x, 3),
                       round(latest[name].twist.angular.z, 3)]
                for name in commands if name in latest}

    arm = node.create_client(SetBool, 'control/arm')
    nav = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    wait(nav.server_is_ready, 'Nav2')
    wait(arm.service_is_ready, 'the motion gate')
    wait(lambda: 'map' in latest and 'local' in latest and have_pose(), 'map, costmap and TF')

    for name in ('controller_server', 'planner_server', 'collision_monitor',
                 'local_costmap/local_costmap'):
        dump = subprocess.run(['ros2', 'param', 'dump', f'/{name}'],
                              capture_output=True, text=True, timeout=30)
        (args.out / f'params-{name.split("/")[-1]}.yaml').write_text(dump.stdout)

    def drive(record, goal):
        """Send one goal and return how it ended."""
        armed = arm.call_async(SetBool.Request(data=True))
        wait(armed.done, 'arming')
        if not armed.result().success:
            return f'not armed: {armed.result().message}'
        request = NavigateToPose.Goal()
        request.pose.header.frame_id = 'map'
        request.pose.header.stamp = node.get_clock().now().to_msg()
        request.pose.pose.position.x, request.pose.pose.position.y = goal[:2]
        request.pose.pose.orientation.z = math.sin(goal[2] / 2)
        request.pose.pose.orientation.w = math.cos(goal[2] / 2)
        sent = nav.send_goal_async(request)
        wait(sent.done, 'goal receipt')
        handle = sent.result()
        if not handle.accepted:
            return 'rejected'
        outcome = handle.get_result_async()
        began = time.monotonic()
        while not outcome.done() and time.monotonic() - began < args.timeout:
            spin(0.2)
            record['timeline'].append({
                't': round(time.monotonic() - began, 1), 'pose': planar('map', 'base_link'),
                'velocity': velocities()})
        if not outcome.done():
            wait(handle.cancel_goal_async().done, 'cancel')
            return 'timeout'
        done = outcome.result()
        if done.status == GoalStatus.STATUS_SUCCEEDED:
            return 'succeeded'
        return done.result.error_msg or f'status {done.status}'

    results = []
    try:
        for number in range(1, args.goals + 1):
            spin(args.pause)
            start = planar('map', 'base_link')
            goal = pick_goal(grid_of(latest['map']), start, args.turn)
            record = {'goal_number': number, 'start': start, 'goal': goal, 'timeline': []}
            results.append(record)
            if goal is None:
                record['result'] = 'no free goal on the observed map'
                print(f'goal {number}: {record["result"]}', flush=True)
                continue
            record['result'] = drive(record, goal)
            # Evidence at the moment the goal ended, in the frames Nav2 used.
            end = planar('map', 'base_link')
            local = grid_of(latest['local'])
            here = planar('odom', 'base_link')
            record.update(end=end, remaining=math.dist(end[:2], goal[:2]),
                          local_costmap=local,
                          lethal_ahead_left=nearest_lethal(local, here)[:20])
            if 'tof' in latest:
                cloud = latest['tof']
                record['tof'] = {'frame': cloud.header.frame_id, 'points': [
                    [round(float(v), 3) for v in p] for p in point_cloud2.read_points_list(
                        cloud, field_names=('x', 'y', 'z'), skip_nans=True)]}
            print(f'goal {number}: {record["result"]}; {record["remaining"]:.2f} m left; '
                  f'nearest lethal (forward, left): {record["lethal_ahead_left"][:3]}', flush=True)
    finally:
        if arm.service_is_ready():
            disarm = arm.call_async(SetBool.Request(data=False))
            rclpy.spin_until_future_complete(node, disarm, timeout_sec=5)
        (args.out / 'goals.json').write_text(json.dumps(results))
        node.destroy_node()
        rclpy.shutdown()
    succeeded = sum(r.get('result') == 'succeeded' for r in results)
    print(f'{succeeded} of {args.goals} goals succeeded; evidence in {args.out}')
    return 0 if succeeded == args.goals else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--goals', type=int, default=5)
    parser.add_argument('--turn', type=float, default=0.0,
                        help='preferred goal direction from the heading, radians')
    parser.add_argument('--timeout', type=float, default=90.0, help='seconds per goal')
    parser.add_argument('--pause', type=float, default=6.0,
                        help='seconds to stand before each goal, so mapd can look')
    parser.add_argument('--out', type=Path, default=Path('sim-runs') / time.strftime('%F-%H%M%S'))
    parser.add_argument('--self-check', action='store_true', help='test the geometry, no ROS')
    args = parser.parse_args()
    if args.self_check:
        self_check()
        return 0
    return run(args)


if __name__ == '__main__':
    sys.exit(main())
