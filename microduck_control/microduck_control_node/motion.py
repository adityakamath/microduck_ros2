"""Validation and limits for planar velocity commands."""

import math

# The robot's own values: `pad_drive.vx_min` (robotd-params), MIN_WALK_VX and START_KICK_S (autod).
MAX_REVERSE = 0.3
MIN_WALK_VX = 0.15
START_KICK_S = 0.6


def planar_velocity(twist, limits):
    linear, angular = twist.linear, twist.angular
    if any((linear.z, angular.x, angular.y)):
        return None
    velocity = (linear.x, linear.y, angular.z)
    if not all(math.isfinite(value) for value in velocity):
        return None
    floors = (-min(limits[0], MAX_REVERSE), -limits[1], -limits[2])
    return tuple(
        max(floor, min(limit, value)) for value, limit, floor in zip(velocity, limits, floors)
    )


def walkable(vx, walking_s, max_speed):
    """Turn a forward speed into one the gait acts on, as the robot's autonomy does."""
    if vx < 0.0:
        return vx
    if vx <= 0.01:
        return 0.0
    if walking_s < START_KICK_S:
        return max_speed
    return max(vx, min(MIN_WALK_VX, max_speed))
