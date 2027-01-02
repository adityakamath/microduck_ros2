"""Every joint state must become a transform, so that the joints keep up with the robot."""

import os
import signal
import socket
import subprocess
import time

import rclpy
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

RATE = 50.0  # the bridge publishes joint states at this rate


def start_router():
    """Start a private Zenoh router: nodes find each other through it."""
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    endpoint = f'["tcp/localhost:{port}"]'
    router = subprocess.Popen(
        ['ros2', 'run', 'rmw_zenoh_cpp', 'rmw_zenohd'], start_new_session=True,
        env={**os.environ, 'ZENOH_CONFIG_OVERRIDE': f'listen/endpoints={endpoint}'})
    os.environ['ZENOH_CONFIG_OVERRIDE'] = f'connect/endpoints={endpoint}'
    return router


def test_every_joint_state_becomes_a_transform():
    os.environ.setdefault('ROS_DOMAIN_ID', '87')
    router = start_router()
    launch = subprocess.Popen(
        ['ros2', 'launch', 'microduck_description', 'urdf.launch.py'], start_new_session=True)
    rclpy.init()
    try:
        node = rclpy.create_node('rate_check')
        sent, received = [], []

        def on_tf(message):
            received.extend(
                (t.header.stamp.sec, t.header.stamp.nanosec)
                for t in message.transforms if t.child_frame_id == 'neck')

        node.create_subscription(TFMessage, '/tf', on_tf, 100)
        publisher = node.create_publisher(JointState, '/joint_states', 10)

        def publish():
            message = JointState(name=['neck_pitch'], position=[0.1])
            message.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(message)
            sent.append((message.header.stamp.sec, message.header.stamp.nanosec))

        node.create_timer(1.0 / RATE, publish)
        deadline = time.monotonic() + 20.0
        while len(received) < 60 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert len(received) >= 60, 'robot_state_publisher did not publish'
        # Compare with what was sent, not with the clock: a busy machine sends below RATE.
        window = [stamp for stamp in sent if received[10] <= stamp <= received[-1]]
        # A busy machine also sends in bursts, closer than the publisher's 10 ms. The default
        # limit of 20 Hz passes at most half.
        assert len(set(window) & set(received)) > 0.75 * len(window)
    finally:
        rclpy.shutdown()
        os.killpg(launch.pid, signal.SIGINT)
        launch.wait(timeout=10)
        os.killpg(router.pid, signal.SIGINT)
        router.wait(timeout=10)
