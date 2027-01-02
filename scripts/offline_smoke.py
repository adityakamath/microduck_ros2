"""Run the Microduck stack against a local synthetic WebRTC robot."""

import argparse
import atexit
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import time

from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import PointStamped, PoseStamped, TwistStamped
import gi
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import FollowWaypoints, NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, JointState, Joy
from std_srvs.srv import SetBool, Trigger

# The bridge import comes first: it loads the GStreamer libraries that gi needs on macOS.
from microduck_bridge_node.node import API_VERSION  # noqa: E402, I100
from microduck_bridge_node.webrtc import load_gstreamer  # noqa: E402, I100

load_gstreamer()
gi.require_version('Gst', '1.0')
gi.require_version('GstWebRTC', '1.0')
from gi.repository import GLib, Gst, GstWebRTC  # noqa: E402, I100


def run(mode, log):
    profile = {'deck': 'teleop', 'progress': 'navigation'}.get(mode, mode)
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    url = f'ws://127.0.0.1:{port}'
    sender = Gst.parse_launch(
        f'webrtcsink name=duck run-signalling-server=true signalling-server-host=127.0.0.1 '
        f'signalling-server-port={port} video-caps=video/x-h264 '
        'videotestsrc is-live=true ! video/x-raw,width=322,height=240,framerate=15/1 ! '
        'x264enc tune=zerolatency ! h264parse ! video/x-h264,profile=constrained-baseline ! duck.'
    )
    sink = sender.get_by_name('duck')
    sink.get_property('signaller').set_property('uri', url)
    sink.set_property('stun-server', None)
    channels, requests, moves = [], [], []
    subscribed = set()
    replies = {
        'hello': {'api_version': API_VERSION},
        'robot.subscribe': {
            'accepted': True,
            'skills': ['bow', 'excited', 'yes', 'no'],
            'sitstand': 'fixture',
            'ground_pick': 'fixture',
        },
        'robot.model': {
            'joint_names': ['left_knee', 'mouth'],
            'tof_beams': [[1, 0, 0]],
        },
        'media.video': {'width': 322, 'height': 240, 'rotate': 0},
        'robot.health': {'healthy': True},
        'map.grid': {
            'width': 80,
            'height': 80,
            'res_m': 0.05,
            'origin': [-2, -2],
            'cells': '.' * 6400,
        },
    }

    def send(ch, payload):
        if ch.get_property('ready-state') != GstWebRTC.WebRTCDataChannelState.OPEN:
            return
        try:
            ch.send_string_full(json.dumps({'jsonrpc': '2.0', **payload}))
        except GLib.Error:
            if ch.get_property('ready-state') == GstWebRTC.WebRTCDataChannelState.OPEN:
                raise

    def respond(ch, text):
        req = json.loads(text)
        method = req['method']
        requests.append(req)
        subscribed.add(method)
        if method == 'robot.move':
            moves.append((time.monotonic(), req['params']))
        if method == 'robot.relax':
            send(
                ch,
                {
                    'id': req['id'],
                    'result': {'accepted': False, 'reason': 'fixture refusal'},
                },
            )
        elif 'id' in req:
            send(ch, {'id': req['id'], 'result': replies.get(method, {'accepted': True})})

    def add_channel(_element, _peer_id, peer):
        channel = peer.emit('create-data-channel', 'control', None)
        channels.append(channel)
        channel.connect('on-message-string', respond)

    sink.connect('consumer-added', add_channel)
    sender.set_state(Gst.State.PLAYING)
    consumer = Node('microduck_test_subscriber')
    actions = []
    seen = {}
    consumer.create_subscription(
        JointState,
        'joint_states',
        lambda m: seen.update(joints=m),
        qos_profile_sensor_data,
    )
    consumer.create_subscription(
        DiagnosticArray,
        'robot/safety_status',
        lambda m: seen.update(safety=m),
        qos_profile_sensor_data,
    )
    consumer.create_subscription(
        Image,
        'camera/image_raw',
        lambda m: seen.update(camera=m),
        qos_profile_sensor_data,
    )
    arm = consumer.create_client(SetBool, 'control/arm')

    launch = subprocess.Popen(
        [
            'ros2',
            'launch',
            'microduck_bringup',
            'bringup.launch.py',
            f'mode:={profile}',
            f'signaller:={url}',
            f"joy:={str(mode == 'deck').lower()}",
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    x, y = 0.0, 0.0
    yaw = math.pi if mode == 'progress' else 0.0
    frozen = False
    yaw_rate_limit = 0.2 if mode == 'progress' else math.inf
    next_sample = 0.0
    localized = True
    obstacle = False
    head_present = False

    def tick():
        nonlocal next_sample, x, y, yaw
        now = time.monotonic()
        opened = (
            channels
            and channels[-1].get_property('ready-state') == GstWebRTC.WebRTCDataChannelState.OPEN
        )
        if opened and 'robot.subscribe' in subscribed and now >= next_sample:
            dt = 0.02 if not next_sample else min(now - (next_sample - 0.02), 0.1)
            next_sample = now + 0.02
            ch = channels[-1]
            stamp = time.monotonic_ns()
            if moves and now - moves[-1][0] < 0.4 and not frozen:
                command = moves[-1][1]
                if mode == 'progress':
                    # A slow turn must outlast the progress timeout without translating.
                    vx, vy = command['vx'], command['vy']
                    x += (math.cos(yaw) * vx - math.sin(yaw) * vy) * dt
                    y += (math.sin(yaw) * vx + math.cos(yaw) * vy) * dt
                    yaw += max(-yaw_rate_limit, min(yaw_rate_limit, command['vyaw'])) * dt
                else:
                    x += command['vx'] * 0.02
                    yaw += command['vyaw'] * 0.02
            send(
                ch,
                {
                    'method': 'robot.state',
                    'params': {
                        't_ns': stamp,
                        't': now,
                        'joints': [0.2, 0.3],
                        'imu': {
                            'gyro': [0, 0, 0],
                            'quat': [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)],
                        },
                        'odom': {'position': [x, y, 0.105], 'yaw': yaw},
                        'safety': {'fallen': False, 'limp': False, 'picked_up': False},
                        'frames': {'tof': {'pos': [0.06, 0, 0.10], 'quat': [1, 0, 0, 0]}},
                    },
                },
            )
            if 'map.stream' in subscribed:
                map_pose = (
                    {'pose': {'x': x, 'y': y, 'yaw': yaw}} if localized else {'lost': 'carried'}
                )
                send(ch, {'method': 'map.state', 'params': {'t_ns': stamp, **map_pose}})
            if head_present and 'head_imu.stream' in subscribed:
                send(
                    ch,
                    {
                        'method': 'head_imu.frame',
                        'params': {
                            't_ns': stamp,
                            'gyro': [0, 0, 0],
                            'quat': [1, 0, 0, 0],
                            'accel': [0, 0, 9.8],
                            'temp_c': 33,
                        },
                    },
                )
            if 'tof.stream' in subscribed:
                send(
                    ch,
                    {
                        'method': 'tof.frame',
                        'params': {
                            't_ns': stamp,
                            'rows': 1,
                            'cols': 1,
                            'distance_mm': [180 if obstacle else 950],
                            'status': [5],
                        },
                    },
                )
        rclpy.spin_once(consumer, timeout_sec=0.01)

    def wait(condition, seconds=15, name='condition'):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            assert launch.poll() is None, 'bringup exited early'
            tick()
            if condition():
                return
        raise AssertionError(
            f'timeout waiting for {name}; moves={moves[-3:]} requests={requests[-3:]}'
        )

    def stamp_msg(msg):
        msg.header.frame_id = 'trunk_base'
        msg.header.stamp = consumer.get_clock().now().to_msg()

    def call(client, request):
        wait(client.service_is_ready, name='service ' + client.srv_name)
        future = client.call_async(request)
        wait(future.done, name='response ' + client.srv_name)
        return future.result()

    def moving():
        return moves and moves[-1][1]['vx'] > 0.05

    try:
        wait(
            lambda: {'joints', 'safety', 'camera'} <= seen.keys() and 'map.grid' in subscribed,
            name='robot telemetry and decoded camera',
        )
        assert (seen['camera'].width, seen['camera'].height) == (322, 240)
        if mode == 'deck':
            joy = consumer.create_publisher(Joy, 'joy', 1)
            consumer.create_subscription(
                Imu,
                'head_imu/data',
                lambda msg: seen.update(head=msg),
                qos_profile_sensor_data,
            )

            def graph_publisher(topic, present=True):
                endpoints = consumer.get_publishers_info_by_topic(topic)
                return any(ep.node_name == 'microduck_bridge' for ep in endpoints) == present

            def graph_subscription(topic, present=True):
                endpoints = consumer.get_subscriptions_info_by_topic(topic)
                return any(ep.node_name == 'microduck_bridge' for ep in endpoints) == present

            assert graph_publisher('/head_imu/data', False)
            assert graph_publisher('/camera/camera_info', False)
            assert graph_subscription('/control/look_at', False)
            head_present = True
            wait(
                lambda: graph_publisher('/head_imu/data') and 'head' in seen,
                name='late head IMU',
            )
            head_present = False
            quiet_until = time.monotonic() + 3.0
            wait(lambda: time.monotonic() >= quiet_until, name='quiet head IMU')
            assert graph_publisher('/head_imu/data')
            gaze = consumer.create_publisher(PointStamped, 'control/look_at', 1)
            wait(
                lambda: graph_subscription('/control/look_at'),
                name='lazy gaze subscription',
            )
            consumer.destroy_publisher(gaze)
            wait(
                lambda: graph_subscription('/control/look_at', False),
                name='retired gaze subscription',
            )

            def joy_sample(buttons=(), axes=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)):
                message = Joy(axes=list(axes), buttons=[int(i in buttons) for i in range(15)])
                stamp_msg(message)
                joy.publish(message)

            def drive_joy(buttons=(), axes=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0), duration=0.16):
                end = time.monotonic() + duration
                while time.monotonic() < end:
                    joy_sample(buttons, axes)
                    tick()

            wait(lambda: joy.get_subscription_count() > 0, name='external Joy subscriber')
            drive_joy()
            drive_joy([7])  # L3 arms
            # Hold R3 until the duck moves: arming can take longer than one short press.
            wait(
                lambda: joy_sample([8], [0.0, 1.0, 0.0, 0.0, 0.0, 0.0]) or moving(),
                name='Steam Deck R3 drive',
            )
            assert moves[-1][1]['vx'] == 0.4
            went_at = moves[-1][0]
            drive_joy()
            wait(
                lambda: moves[-1][0] > went_at and not any(moves[-1][1].values()),
                name='R3 release',
            )
            assert graph_publisher('/map')
            first_channel = channels[-1]
            first_channel.close()
            wait(
                lambda: graph_publisher('/map', False) and graph_publisher('/tf', False),
                name='bridge data endpoints retired on disconnect',
            )
            wait(
                lambda: channels[-1] != first_channel and graph_publisher('/map'),
                name='fresh WebRTC session and map',
            )
            seen.pop('joints', None)
            wait(lambda: 'joints' in seen, name='fresh joints after reconnect')
            assert sum(row['method'] == 'robot.subscribe' for row in requests) >= 2
            print(
                'PASS: Steam Deck Joy mapping, lazy endpoints, and reconnect',
                flush=True,
            )
        elif mode == 'teleop':
            enabled = consumer.create_client(SetBool, 'robot/enable')
            skill = consumer.create_client(Trigger, 'robot/skills/bow')
            stop = consumer.create_client(Trigger, 'control/stop')
            relax = consumer.create_client(Trigger, 'robot/relax')
            cmd = consumer.create_publisher(TwistStamped, 'cmd_vel/teleop', 1)
            wait(lambda: cmd.get_subscription_count() > 0, name='motion gate input')

            def publish_drive(speed):
                msg = TwistStamped()
                stamp_msg(msg)
                msg.twist.linear.x = speed
                cmd.publish(msg)

            for _ in range(10):
                publish_drive(0.6)
                tick()
            assert not moves, moves
            assert call(enabled, SetBool.Request(data=True)).success
            refusal = call(relax, Trigger.Request())
            assert not refusal.success and refusal.message == 'fixture refusal', refusal
            assert call(skill, Trigger.Request()).success
            armed = call(arm, SetBool.Request(data=True))
            assert armed.success, armed.message

            wait(lambda: (publish_drive(0.6) or moving()), name='bounded velocity')
            assert moves[-1][1]['vx'] == 0.4
            went_at = moves[-1][0]
            wait(
                lambda: moves[-1][0] > went_at and not any(moves[-1][1].values()),
                name='watchdog zero',
            )
            assert call(stop, Trigger.Request()).success
            print(
                'PASS: teleop gate, command expiry, and service refusal',
                flush=True,
            )
        else:
            consumer.create_subscription(
                DiagnosticArray,
                'localization/state',
                lambda msg: seen.update(localization=msg),
                qos_profile_sensor_data,
            )

            def localization_is(level):
                message = seen.get('localization')
                if message is None:
                    return False
                stamp = message.header.stamp
                age = consumer.get_clock().now().nanoseconds - (
                    stamp.sec * 1_000_000_000 + stamp.nanosec
                )
                return -100_000_000 <= age < 1_000_000_000 and any(
                    status.name == 'microduck/localization' and status.level == level
                    for status in message.status
                )

            waypoints = ActionClient(consumer, FollowWaypoints, 'follow_waypoints')
            actions.append(waypoints)
            nav_state = consumer.create_client(GetState, 'bt_navigator/get_state')
            waypoint_state = consumer.create_client(GetState, 'waypoint_follower/get_state')
            end = time.monotonic() + 40
            while (
                call(nav_state, GetState.Request()).current_state.id != State.PRIMARY_STATE_ACTIVE
            ):
                assert time.monotonic() < end, 'Nav2 never became active'
            wait(waypoints.server_is_ready, name='Nav2 FollowWaypoints')
            while (
                call(waypoint_state, GetState.Request()).current_state.id
                != State.PRIMARY_STATE_ACTIVE
            ):
                assert time.monotonic() < end, 'Waypoint follower never became active'
            wait(lambda: localization_is(DiagnosticStatus.OK), name='fresh localization')
            armed = call(arm, SetBool.Request(data=True))
            assert armed.success, armed.message
            if mode == 'progress':
                nav = ActionClient(consumer, NavigateToPose, 'navigate_to_pose')
                actions.append(nav)
                wait(nav.server_is_ready, name='Nav2 NavigateToPose')

                def send_goal():
                    goal = NavigateToPose.Goal()
                    goal.pose.header.frame_id = 'map'
                    goal.pose.header.stamp = consumer.get_clock().now().to_msg()
                    goal.pose.pose.position.x = 0.85
                    goal.pose.pose.orientation.w = 1.0
                    sent = nav.send_goal_async(goal)
                    wait(sent.done, name='progress goal accepted')
                    handle = sent.result()
                    assert handle.accepted
                    return handle, handle.get_result_async()

                handle, result = send_goal()
                wait(
                    lambda: moves and abs(moves[-1][1]['vyaw']) > 0.1,
                    name='initial rotation command',
                )
                started = time.monotonic()
                start_yaw = yaw
                ticks = [started]

                def turn_report():
                    sent = [(at, move['vyaw']) for at, move in moves if at >= started]
                    times = [started] + [at for at, _ in sent] + [ticks[-1]]
                    return (
                        f'turned {math.remainder(yaw - start_yaw, math.tau):.2f} rad in '
                        f'{ticks[-1] - started:.1f} s; {len(sent)} commands, '
                        f'{sum(rate > 0.1 for _, rate in sent)} left, '
                        f'{sum(rate < -0.1 for _, rate in sent)} right; longest wait for a '
                        f'command {max(b - a for a, b in zip(times, times[1:])):.2f} s, for the '
                        f'test loop {max(b - a for a, b in zip(ticks, ticks[1:] or ticks)):.2f} s')

                while time.monotonic() - started < 9.0:
                    tick()
                    ticks.append(time.monotonic())
                    assert not result.done(), (
                        f'Navigation ended while the robot was turning: {turn_report()}; '
                        f'{result.result()}')
                    assert math.hypot(x, y) < 0.08, 'Expected an in-place turn'
                assert abs(math.remainder(yaw - start_yaw, math.tau)) > 0.5
                print('PASS: turning without translation stays active beyond 8 s', flush=True)
                yaw_rate_limit = math.inf
                wait(lambda: math.hypot(x, y) > 0.1, name='walking after rotation')
                assert not result.done() or result.result().status == GoalStatus.STATUS_SUCCEEDED
                cancel = handle.cancel_goal_async()
                wait(cancel.done, name='cancel turning goal')
                wait(result.done, name='turning goal finished')

                # The same valid command stream now reaches a body that cannot move.
                frozen = True
                handle, result = send_goal()
                stalled_at = time.monotonic()
                wait(result.done, seconds=15, name='stationary robot progress timeout')
                outcome = result.result()
                assert outcome.status == GoalStatus.STATUS_ABORTED, outcome
                assert 'progress' in outcome.result.error_msg.lower(), outcome.result
                assert time.monotonic() - stalled_at >= 7.5
                print('PASS: a stationary body aborts for failure to make progress', flush=True)
            else:
                goal = FollowWaypoints.Goal()
                for x_target in (0.85, 1.0):
                    pose = PoseStamped()
                    pose.header.frame_id = 'map'
                    pose.header.stamp = consumer.get_clock().now().to_msg()
                    pose.pose.position.x = x_target
                    pose.pose.orientation.w = 1.0
                    goal.poses.append(pose)

                def send_waypoints():
                    sent = waypoints.send_goal_async(goal)
                    wait(sent.done, name='Nav2 goal receipt')
                    handle = sent.result()
                    assert handle.accepted, 'Nav2 rejected the test waypoints'
                    return handle, handle.get_result_async()

                handle, result = send_waypoints()
                wait(moving, seconds=25, name='Nav2 nonzero velocity at WebRTC')
                obstacle = True
                wait(lambda: not any(moves[-1][1].values()), name='ToF stop zero via Nav2')
                obstacle = False
                wait(
                    lambda: moving() or result.done(),
                    name='Nav2 response after the obstacle clears',
                )
                # The planner may abort a path blocked by the test obstacle.
                if result.done():
                    handle, result = send_waypoints()
                    wait(moving, name='new Nav2 goal after the obstacle clears')
                localized = False
                wait(lambda: localization_is(DiagnosticStatus.WARN), name='lost localization')
                response = call(arm, SetBool.Request(data=True))
                assert (
                    not response.success and 'fresh localized pose' in response.message
                ), response
                cancel = handle.cancel_goal_async()
                wait(cancel.done, name='cancel goal')
                wait(result.done, name='waypoint action finishes')
            manager = consumer.create_client(
                ManageLifecycleNodes, 'lifecycle_manager_navigation/manage_nodes'
            )
            shutdown = call(
                manager,
                ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.SHUTDOWN),
            )
            assert shutdown.success, 'Nav2 lifecycle shutdown failed'
            if mode != 'progress':
                print('PASS: Nav2 waypoints, ToF stop, and lost localization', flush=True)
    finally:
        try:
            if launch.poll() is None:
                launch.send_signal(signal.SIGINT)
            try:
                status = launch.wait(timeout=15)
            except subprocess.TimeoutExpired:
                status = None
            if status != 0:
                try:
                    os.killpg(launch.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                launch.wait()
        finally:
            # An action client keeps its node in the graph until destroyed.
            for action in actions:
                action.destroy()
            consumer.destroy_node()
            sender.set_state(Gst.State.NULL)


def check_domain(domain):
    probe = Node('microduck_smoke_domain_probe')
    try:
        until = time.monotonic() + 1.0
        while time.monotonic() < until:
            other_nodes = set(probe.get_node_names()) - {probe.get_name()}
            if other_nodes:
                names = ', '.join(sorted(other_nodes))
                raise SystemExit(
                    f'ROS domain {domain} already has nodes: {names}. Choose an unused --domain.'
                )
            rclpy.spin_once(probe, timeout_sec=0.1)
    finally:
        probe.destroy_node()


def start_router():
    """Start a private Zenoh router, so that a router of yours stays out of the check."""
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    endpoint = f'["tcp/localhost:{port}"]'
    router = subprocess.Popen(
        ['ros2', 'run', 'rmw_zenoh_cpp', 'rmw_zenohd'], start_new_session=True,
        env={**os.environ, 'ZENOH_CONFIG_OVERRIDE': f'listen/endpoints={endpoint}'},
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    os.environ['ZENOH_CONFIG_OVERRIDE'] = f'connect/endpoints={endpoint}'
    return router


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        'scenario',
        choices=('all', 'deck', 'teleop', 'navigation', 'progress'),
        default='all',
        nargs='?',
    )
    parser.add_argument(
        '--domain', type=int, default=93, help='Unused local ROS domain (default: 93)'
    )
    parser.add_argument('--logs', type=Path, default=Path('smoke-logs'))
    args = parser.parse_args()
    if not __debug__:
        parser.error('run this smoke check with Python assertions enabled')
    if not 0 <= args.domain <= 101:
        parser.error('--domain must be between 0 and 101')
    args.logs.mkdir(parents=True, exist_ok=True)
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.pop('ROS_STATIC_PEERS', None)
    router = start_router()
    atexit.register(os.killpg, router.pid, signal.SIGINT)
    Gst.init(None)
    missing = [
        element
        for element in (
            'webrtcsink',
            'webrtcsrc',
            'videotestsrc',
            'x264enc',
            'h264parse',
            'avdec_h264',
        )
        if Gst.ElementFactory.find(element) is None
    ]
    if missing:
        parser.error('GStreamer elements unavailable: ' + ', '.join(missing))
    modes = (
        ('deck', 'teleop', 'navigation', 'progress')
        if args.scenario == 'all' else (args.scenario,)
    )
    for mode in modes:
        log_path = args.logs / f'{mode}.log'
        print(f'Running {mode}; bringup log: {log_path}', flush=True)
        rclpy.init()
        try:
            check_domain(args.domain)
            try:
                with log_path.open('w') as log:
                    run(mode, log)
            except AssertionError:
                # CI shows only this output, so say what the bringup reported.
                lines = log_path.read_text(errors='replace').splitlines()
                problems = [line for line in lines if '[WARN]' in line or '[ERROR]' in line]
                print('\n'.join(problems[-30:]), flush=True)
                raise
        finally:
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
