"""The joints must move as often as the robot does."""

import os
import signal
import subprocess
import time

import rclpy
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

RATE = 50.0  # the bridge publishes joint states at this rate


def test_joint_transforms_keep_up_with_the_joint_states():
    os.environ.setdefault('ROS_DOMAIN_ID', '87')
    # Discovery by multicast does not work on every CI runner.
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    launch = subprocess.Popen(
        ['ros2', 'launch', 'microduck_description', 'urdf.launch.py'], start_new_session=True)
    rclpy.init()
    try:
        node = rclpy.create_node('rate_check')
        stamps = []

        def on_tf(message):
            stamps.extend(
                t.header.stamp for t in message.transforms if t.child_frame_id == 'neck')

        node.create_subscription(TFMessage, '/tf', on_tf, 100)
        publisher = node.create_publisher(JointState, '/joint_states', 10)

        def publish():
            message = JointState(name=['neck_pitch'], position=[0.1])
            message.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(message)

        node.create_timer(1.0 / RATE, publish)
        deadline = time.monotonic() + 20.0
        while len(stamps) < 60 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert len(stamps) >= 60, 'robot_state_publisher did not publish'
        first, last = (s.sec + s.nanosec * 1e-9 for s in (stamps[10], stamps[-1]))
        assert (len(stamps) - 11) / (last - first) > 0.9 * RATE
    finally:
        rclpy.shutdown()
        os.killpg(launch.pid, signal.SIGINT)
        launch.wait(timeout=10)
