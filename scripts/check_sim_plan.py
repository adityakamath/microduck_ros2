#!/usr/bin/env python3
"""Check a short leftward Nav2 plan without arming or commanding the duck."""

import math
import time

from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def check(node):
    """Require live localization, both TF edges and a path on observed floor."""
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    planner = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
    grid = None
    localized = None

    def on_map(msg):
        nonlocal grid
        grid = msg

    def on_state(msg):
        nonlocal localized
        localized = None
        for status in msg.status:
            if status.name == 'microduck/localization' and status.level == DiagnosticStatus.OK:
                localized = Time.from_msg(msg.header.stamp)

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, 'map', on_map, qos)
    node.create_subscription(DiagnosticArray, 'localization/state', on_state, 1)

    def fresh(stamp):
        return stamp is not None and 0 <= (node.get_clock().now() - stamp).nanoseconds < 1e9

    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if not (grid and grid.header.frame_id == 'map' and fresh(localized)):
            continue
        if not planner.server_is_ready():
            continue
        try:
            edges = [('map', 'odom'), ('odom', 'base_link'), ('map', 'base_link')]
            transforms = [buffer.lookup_transform(a, b, Time()) for a, b in edges]
        except TransformException:
            continue
        if all(fresh(Time.from_msg(t.header.stamp)) for t in transforms):
            break
    else:
        raise SystemExit(f'Not ready: map={bool(grid)}, localized={fresh(localized)}, '
                         f'planner={planner.server_is_ready()}. Check TF and mapd.')
    pose = transforms[-1].transform
    q = pose.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
    goal = ComputePathToPose.Goal()
    goal.goal.header.frame_id = 'map'
    target = goal.goal.pose
    target.position.x = pose.translation.x - 0.35 * math.sin(yaw)
    target.position.y = pose.translation.y + 0.35 * math.cos(yaw)
    target.orientation.z = math.sin(yaw / 2)
    target.orientation.w = math.cos(yaw / 2)

    def wait(future):
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        if not future.done():
            raise SystemExit('Planner timed out')
        return future.result()

    handle = wait(planner.send_goal_async(goal))
    if not handle.accepted:
        raise SystemExit('Planner rejected the goal')
    response = wait(handle.get_result_async())
    path = response.result.path
    if response.status != GoalStatus.STATUS_SUCCEEDED or not path.poses:
        raise SystemExit(f'No plan: {response.result.error_msg}')
    if not fresh(localized) or path.header.frame_id != 'map':
        raise SystemExit('Lost localization or unexpected path frame')
    info = grid.info
    if abs(info.origin.orientation.w) < 0.999999:
        raise SystemExit('Expected an axis-aligned Microduck map')
    end = path.poses[-1].pose.position
    if math.hypot(end.x - target.position.x, end.y - target.position.y) > 0.1:
        raise SystemExit('Plan ends outside the configured planner tolerance')
    points = [pose.translation, *(point.pose.position for point in path.poses), target.position]
    for p in points:
        x = math.floor((p.x - info.origin.position.x) / info.resolution)
        y = math.floor((p.y - info.origin.position.y) / info.resolution)
        if not (0 <= x < info.width and 0 <= y < info.height):
            raise SystemExit('Path leaves the map')
        value = grid.data[y * info.width + x]
        if value != 0:
            raise SystemExit(f'Path crosses cell ({x}, {y}) with occupancy {value}')
    print(f'PASS: {len(path.poses)} poses on observed floor, '
          f'goal ({target.position.x:.2f}, {target.position.y:.2f}) m')
    listener.unregister()


if __name__ == '__main__':
    with rclpy.init():
        node = rclpy.create_node('check_sim_plan')
        try:
            check(node)
        finally:
            node.destroy_node()
