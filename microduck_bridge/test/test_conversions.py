import math
from pathlib import Path
import struct
from types import SimpleNamespace
import xml.etree.ElementTree as ET

from microduck_bridge_node.conversions import (
    base_position,
    diagnostic_values,
    joint_intent,
    map_from_odom,
    multiply_quaternions,
    occupancy,
    OdomHistory,
    pose_intent,
    quaternion,
    RobotClock,
    tof_points,
    yaw_quaternion,
)
import pytest


def test_quaternion_and_body_offset_for_a_tilted_duck():
    # The body is pitched 90 degrees, so trunk height must be subtracted in odom X.
    rotation = quaternion([1, 0, 1, 0])
    assert rotation == pytest.approx((0, math.sqrt(0.5), 0, math.sqrt(0.5)))
    assert base_position([3, 2, 1], rotation, 0.105) == pytest.approx([2.895, 2, 1])
    with pytest.raises(ValueError):
        quaternion([0, 0, 0, 0])


def test_camera_clockwise_pixel_rotation_is_about_optical_z():
    assert multiply_quaternions((0, 0, 0, 1), yaw_quaternion(math.pi / 2)) == pytest.approx(
        (0, 0, math.sqrt(0.5), math.sqrt(0.5))
    )


def test_description_mount_and_wire_jaw_name():
    # An upstream vendoring refresh can silently invalidate the base offset or the jaw alias.
    urdf = Path(__file__).resolve().parents[2] / 'microduck_description/urdf/microduck.urdf'
    root = ET.parse(urdf).getroot()
    joint = root.find("./joint[@name='floating_base']")
    assert joint.find('parent').get('link') == 'base_link'
    assert joint.find('child').get('link') == 'trunk_base'
    assert tuple(map(float, joint.find('origin').get('xyz').split())) == (0, 0, 0.105)
    assert root.find("./joint[@name='jaw']").get('type') == 'revolute'


def test_map_alignment_uses_bracketing_odometry_and_shortest_yaw():
    history = OdomHistory()
    history.add(100_000_000, (2, 2, math.radians(175)))
    history.add(200_000_000, (4, 2, math.radians(-175)))
    assert history.at(99_000_000) is None
    assert history.at(201_000_000) is None
    assert history.at(150_000_000) == pytest.approx((3, 2, math.pi))
    assert map_from_odom((4, 6, math.pi / 2), history.at(150_000_000)) == pytest.approx(
        (2, 9, -math.pi / 2)
    )


def test_invalid_tof_returns_keep_their_grid_slots():
    data = tof_points([500, 300, -20, 2000], [5, 255, 9, 9], [[1, 0, 0]] * 4)
    points = list(struct.iter_unpack('<fff', data))
    assert points[0] == (0.5, 0, 0)
    assert all(math.isnan(value) for point in points[1:3] for value in point)
    assert points[3] == (2, 0, 0)


def test_grid_preserves_wire_row_order_and_unknown_cells():
    assert occupancy('?#..', 2, 2) == [-1, 100, 0, 0]
    with pytest.raises(ValueError):
        occupancy('?#', 2, 2)


def test_capture_time_uses_same_clock_as_robot_state():
    clock = RobotClock()
    assert clock.local(0, 10_000) == 10_000
    clock.anchor(2_000, 10_000)
    clock.anchor(3_000, 11_500)
    assert clock.local(2_400, 11_500) == 10_400


def test_status_leaf_values_are_individual_diagnostic_entries():
    fields = {
        'safety': {'fallen': False, 'gain': None},
        'loop': {'hz': 50.0},
        'limited_by': ['deadman', 'thermal'],
        'note': 'Policy holding',
    }
    assert dict(diagnostic_values(fields)) == {
        'safety.fallen': 'false',
        'safety.gain': 'null',
        'loop.hz': '50.0',
        'limited_by[0]': 'deadman',
        'limited_by[1]': 'thermal',
        'note': 'Policy holding',
    }


def test_joint_targets_only_address_the_head_or_jaw():
    target = SimpleNamespace(
        positions=[0.1, 0.2, 0.3, 0.4],
        velocities=[],
        accelerations=[],
        effort=[],
        time_from_start=SimpleNamespace(sec=0, nanosec=0),
    )
    assert joint_intent(['head_yaw', 'neck_pitch', 'head_pitch', 'head_roll'], target) == (
        'robot.head',
        {'head_yaw': 0.1, 'neck_pitch': 0.2, 'head_pitch': 0.3, 'head_roll': 0.4},
    )
    target.positions = [math.radians(12.5)]
    method, params = joint_intent(['jaw'], target)
    assert method == 'robot.mouth'
    assert params['open'] == pytest.approx(0.5)
    with pytest.raises(ValueError):
        joint_intent(['left_knee'], target)


def test_body_offsets_accept_height_roll_and_pitch_and_clear_at_nominal():
    position = SimpleNamespace(x=0.0, y=0.0, z=-0.01)
    orientation = SimpleNamespace(x=math.sin(0.05), y=0.0, z=0.0, w=math.cos(0.05))
    params = pose_intent(position, orientation)
    assert params['roll'] == pytest.approx(0.1)
    assert params['active']
    position.z = 0.0
    orientation.x, orientation.w = 0.0, 1.0
    assert pose_intent(position, orientation)['active'] is False
    orientation.z = 0.1
    with pytest.raises(ValueError):
        pose_intent(position, orientation)


TICK = 20_000_000


def feed(clock, ticks, offset_at, start=1):
    """Feed robot.state ticks. offset_at(i) is the arrival time minus the robot time."""
    stamps = []
    for index in range(start, start + ticks):
        clock.anchor(index * TICK, index * TICK + offset_at(index))
        stamps.append(clock.local(index * TICK, 0))
    return stamps


def test_robot_clock_follows_drift_in_a_long_session():
    clock = RobotClock()
    # 2 microseconds per tick is 100 ppm. It adds up to 30 ms in five minutes.
    stamps = feed(clock, 15_000, lambda index: 1_000_000 + index * 2_000)
    # The window minimum lags by up to 60 s of drift (6 ms). A fixed offset would lag by 30 ms.
    assert stamps[-1] == pytest.approx(15_000 * TICK + 31_000_000, abs=6_100_000)


def test_robot_clock_corrects_a_late_first_tick_without_going_backwards():
    clock = RobotClock()
    stamps = feed(clock, 100, lambda index: 80_000_000 if index == 1 else 5_000_000)
    assert stamps[-1] == 100 * TICK + 5_000_000
    assert all(later > earlier for earlier, later in zip(stamps, stamps[1:]))


def test_robot_clock_ignores_one_delayed_tick():
    clock = RobotClock()
    feed(clock, 10, lambda _: 5_000_000)
    assert feed(clock, 1, lambda _: 200_000_000, start=11) == [11 * TICK + 5_000_000]
