"""Microduck wire geometry and units, independent of ROS and GStreamer."""

import bisect
from collections import deque
import math
import struct


def quaternion(wxyz):
    if len(wxyz) != 4 or not math.isfinite(norm := math.hypot(*wxyz)) or norm < 1e-8:
        raise ValueError('invalid wire quaternion')
    w, x, y, z = (value / norm for value in wxyz)
    return x, y, z, w


def yaw_quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def multiply_quaternions(first, second):
    ax, ay, az, aw = first
    bx, by, bz, bw = second
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def base_position(trunk, orientation, trunk_height):
    # The vendored URDF fixes trunk_base above base_link, along body Z.
    x, y, z, w = orientation
    up = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))
    return tuple(value - trunk_height * axis for value, axis in zip(trunk, up))


def planar_pose(pose):
    return float(pose['x']), float(pose['y']), float(pose['yaw'])


def wrap(angle):
    return math.remainder(angle, math.tau)


def map_from_odom(map_pose, odom_pose):
    mx, my, map_yaw = map_pose
    ox, oy, odom_yaw = odom_pose
    yaw = wrap(map_yaw - odom_yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    return mx - (c * ox - s * oy), my - (s * ox + c * oy), yaw


class OdomHistory:

    """Match mapd's source tick, or interpolate between nearby odometry ticks."""

    def __init__(self):
        self.samples = deque(maxlen=500)

    def add(self, time_ns, pose):
        if time_ns and (not self.samples or time_ns > self.samples[-1][0]):
            self.samples.append((time_ns, pose))

    def at(self, time_ns):
        index = bisect.bisect_left(self.samples, time_ns, key=lambda sample: sample[0])
        if index == len(self.samples):
            return None
        after, next_pose = self.samples[index]
        if after == time_ns:
            return next_pose
        if not index:
            return None
        before, prev_pose = self.samples[index - 1]
        if after - before > 250_000_000:
            return None
        fraction = (time_ns - before) / (after - before)
        x, y, yaw = prev_pose
        next_x, next_y, next_yaw = next_pose
        return (
            x + fraction * (next_x - x),
            y + fraction * (next_y - y),
            wrap(yaw + fraction * wrap(next_yaw - yaw)),
        )


def tof_points(distances, statuses, beams):
    if len(distances) != len(statuses) or len(beams) != len(distances):
        raise ValueError('ToF ranges, status and beam geometry have different sizes')
    data = bytearray()
    for mm, status, beam in zip(distances, statuses, beams):
        # Match tof::Frame::zone. Keep holes in the organized cloud.
        point = (
            [axis * mm / 1000.0 for axis in beam]
            if status in (5, 9) and mm > 0
            else [math.nan] * 3
        )
        data.extend(struct.pack('<fff', *point))
    return bytes(data)


def occupancy(cells, width, height):
    if len(cells) != width * height:
        raise ValueError('map.grid cell count does not match dimensions')
    values = {'?': -1, '.': 0, '#': 100}
    return [values[cell] for cell in cells]


class RobotClock:

    """Translate the robot's monotonic clock using the fastest recent arrivals."""

    WINDOW_NS = 30_000_000_000
    MAX_STEP_NS = 1_000_000  # Below the state period, so stamps never run backwards.

    def __init__(self):
        self.offset = None

    def anchor(self, source_ns, received_ns):
        if not source_ns:
            return
        sample = received_ns - source_ns
        if self.offset is None:
            self.offset = self.best = self.previous = sample
            self.window_start = received_ns
        elif received_ns - self.window_start >= self.WINDOW_NS:
            self.previous, self.best, self.window_start = self.best, sample, received_ns
        else:
            self.best = min(self.best, sample)
        # The least delayed tick of the last one or two windows follows drift and skips jitter.
        step = min(self.previous, self.best) - self.offset
        self.offset += max(-self.MAX_STEP_NS, min(self.MAX_STEP_NS, step))

    def local(self, source_ns, received_ns):
        if source_ns and self.offset is not None:
            return source_ns + self.offset
        return received_ns


def diagnostic_values(fields, prefix=''):
    """Expose status leaves as independently named DiagnosticStatus key/value entries."""
    for name, value in fields.items():
        key = f'{prefix}.{name}' if prefix else name
        yield from _diagnostic_value(key, value)


def _diagnostic_value(key, value):
    if isinstance(value, dict) and value:
        yield from diagnostic_values(value, key)
    elif isinstance(value, list) and value:
        for index, item in enumerate(value):
            yield from _diagnostic_value(f'{key}[{index}]', item)
    elif isinstance(value, bool):
        yield key, 'true' if value else 'false'
    elif value is None:
        yield key, 'null'
    else:
        yield key, str(value)


HEAD_JOINTS = {'neck_pitch', 'head_pitch', 'head_yaw', 'head_roll'}
JAW_CLOSED = math.radians(-5.0)
JAW_OPEN = math.radians(30.0)


def joint_intent(names, point):
    if len(names) != len(point.positions) or len(names) != len(set(names)):
        raise ValueError('one position per unique joint is required')
    if (
        point.velocities
        or point.accelerations
        or point.effort
        or point.time_from_start.sec
        or point.time_from_start.nanosec
    ):
        raise ValueError('the robot accepts instantaneous position setpoints')
    if not all(math.isfinite(value) for value in point.positions):
        raise ValueError('joint positions must be finite')
    if set(names) == HEAD_JOINTS:
        return 'robot.head', dict(zip(names, point.positions))
    if names == ['jaw']:
        angle = point.positions[0]
        if JAW_CLOSED <= angle <= JAW_OPEN:
            return 'robot.mouth', {'open': (angle - JAW_CLOSED) / (JAW_OPEN - JAW_CLOSED)}
    raise ValueError('command either the four neck/head joints or a jaw angle within [-5°, 30°]')


def pose_intent(position, orientation):
    if (
        not math.isfinite(position.z)
        or not -0.025 <= position.z <= 0.010
        or position.x
        or position.y
    ):
        raise ValueError('body translation must be a height offset within [-0.025, 0.010] m')
    x, y, z, w = quaternion((orientation.w, orientation.x, orientation.y, orientation.z))
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    if abs(yaw) > 1e-6 or abs(roll) > 0.260001 or abs(pitch) > 0.260001:
        raise ValueError('body orientation accepts roll and pitch within ±0.26 rad')
    return {
        'z': position.z,
        'roll': roll,
        'pitch': pitch,
        'active': bool(position.z or roll or pitch),
    }
