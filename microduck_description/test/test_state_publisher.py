"""Every joint state must become a transform, so that the joints keep up with the robot."""

import os
import signal
import subprocess
import time

import rclpy
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

RATE = 50.0  # the bridge publishes joint states at this rate


def test_every_joint_state_becomes_a_transform():
    os.environ.setdefault('ROS_DOMAIN_ID', '87')
    # Discovery by multicast does not work on every CI runner.
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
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
        assert len(set(window) & set(received)) > 0.9 * len(window)
    finally:
        rclpy.shutdown()
        os.killpg(launch.pid, signal.SIGINT)
        launch.wait(timeout=10)
