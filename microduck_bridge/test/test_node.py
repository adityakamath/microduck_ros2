"""Bridge behavior that needs ROS messages. The robot and the transport are stand-ins."""

from types import SimpleNamespace

from microduck_bridge_node.node import Bridge
from std_msgs.msg import Header


def rpc_bridge():
    sent = []
    bridge = SimpleNamespace(request_id=0, pending={}, sent=sent)
    bridge._send_json = lambda call: sent.append(call) or True
    return bridge


def test_polling_keeps_one_pending_request_per_method():
    bridge = rpc_bridge()
    assert Bridge._request(bridge, 'robot.health') == 1
    assert Bridge._request(bridge, 'robot.health') is None


def test_commands_that_share_a_method_are_all_sent():
    bridge = rpc_bridge()
    for skill in ('yes', 'no'):
        coroutine = Bridge.command_rpc(bridge, 'robot.do', {'skill': skill})
        bridge.command_replies = getattr(bridge, 'command_replies', {})
        bridge._request = lambda *args, **kwargs: Bridge._request(bridge, *args, **kwargs)
        coroutine.send(None)  # Runs up to the wait for the robot's reply.
        coroutine.close()
    assert [call['params'] for call in bridge.sent] == [{'skill': 'yes'}, {'skill': 'no'}]


def camera_info(intrinsics):
    published = {}
    video = (2, 1, bytes(6), 0)
    bridge = SimpleNamespace(
        transport=SimpleNamespace(sample=lambda kind: video if kind == 'video' else None),
        robot_clock=SimpleNamespace(local=lambda _source, received: received),
        video_meta={'width': 2, 'height': 1, 'intrinsics': intrinsics},
        _header=lambda frame, *_: Header(frame_id=frame),
        _publish=published.__setitem__,
        _retire=lambda _topic: None,
    )
    Bridge._media(bridge)
    info = published['camera/camera_info']
    return info.distortion_model, list(info.d)


def test_camera_info_carries_the_lens_distortion():
    terms = [-0.31, 0.12, 0.001, -0.002, -0.02]
    optics = {'fx': 1.0, 'fy': 1.0, 'cx': 1.0, 'cy': 0.5, 'distortion': terms}
    assert camera_info(optics) == ('plumb_bob', terms)


def test_camera_info_without_a_distortion_model_is_an_ideal_pinhole():
    assert camera_info({'fx': 1.0, 'fy': 1.0, 'cx': 1.0, 'cy': 0.5}) == ('plumb_bob', [0.0] * 5)


def test_ros_clock_offset_follows_a_stepped_system_clock():
    now = SimpleNamespace(nanoseconds=10**18)
    bridge = SimpleNamespace(
        ros_clock_offset=0,
        transport=None,
        reconnect_at=float('inf'),
        get_clock=lambda: SimpleNamespace(now=lambda: now),
    )
    Bridge._tick(bridge)
    first = bridge.ros_clock_offset
    now.nanoseconds += 60 * 10**9
    Bridge._tick(bridge)
    assert abs(bridge.ros_clock_offset - first - 60 * 10**9) < 10**9


def test_a_quiet_topic_stays_advertised():
    retired = []
    bridge = SimpleNamespace(
        commands=None,
        outputs={'head_imu/data': object()},
        _retire=retired.append,
    )
    Bridge._refresh_endpoints(bridge)
    assert retired == []
