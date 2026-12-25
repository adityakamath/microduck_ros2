"""Validation and limits for planar velocity commands."""

import math


def planar_velocity(twist, limits):
    linear, angular = twist.linear, twist.angular
    if any((linear.z, angular.x, angular.y)):
        return None
    velocity = (linear.x, linear.y, angular.z)
    if not all(math.isfinite(value) for value in velocity):
        return None
    return tuple(max(-limit, min(limit, value)) for value, limit in zip(velocity, limits))
