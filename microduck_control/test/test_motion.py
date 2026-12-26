from types import SimpleNamespace

from microduck_control_node.motion import planar_velocity


def twist(vx=0.0, vy=0.0, vz=0.0, yaw=0.0):
    return SimpleNamespace(
        linear=SimpleNamespace(x=vx, y=vy, z=vz),
        angular=SimpleNamespace(x=0.0, y=0.0, z=yaw),
    )


def test_velocity_limits_preserve_direction():
    assert planar_velocity(twist(0.4, -0.5, yaw=0.2), (0.2, 0.15, 0.8)) == (0.2, -0.15, 0.2)


def test_reverse_is_limited_to_the_robot_pad_speed():
    assert planar_velocity(twist(-0.4), (0.4, 0.3, 1.0)) == (-0.3, 0.0, 0.0)


def test_nonplanar_and_nonfinite_commands_are_rejected():
    assert planar_velocity(twist(vz=0.1), (0.2, 0.15, 0.8)) is None
    assert planar_velocity(twist(yaw=float('nan')), (0.2, 0.15, 0.8)) is None


def test_pad_modes_keep_the_native_axes_and_stop_walking_in_head_and_body_modes():
    from microduck_control_node.pad import pad_targets

    assert pad_targets('drive', 0.2, 0.4, 0.6, 0.8) == ((0.4, 0.2, 0.6), None, None)
    movement, head, body = pad_targets('head_drive', 0.2, 0.4, 0.6, 0.8)
    assert movement == (0.4, 0.0, 0.2)
    assert head[1] < 0 < head[2]
    assert body is None
    movement, _, body = pad_targets('body', 1.0, -1.0, 0.0, 0.0)
    assert movement == (0.0, 0.0, 0.0)
    assert body == (-0.025, -0.26)


def test_select_fires_at_both_thresholds_and_release_is_silent():
    from microduck_control_node.pad import HeldButton

    select = HeldButton()
    assert select.update(True, 0.0, (2.0, 4.0)) == (False, [])
    assert select.update(True, 2.0, (2.0, 4.0)) == (False, [0])
    assert select.update(True, 4.0, (2.0, 4.0)) == (False, [1])
    assert select.update(False, 4.1, (2.0, 4.0)) == (False, ())


def test_walk_commands_follow_the_robot_gait_rule():
    """Mirrors autod's walkable(): a start at full speed, then never below the walking floor."""
    from microduck_control_node.motion import walkable

    assert walkable(0.05, 0.0, 0.4) == 0.4  # the start kick
    assert walkable(0.05, 0.59, 0.4) == 0.4
    assert walkable(0.05, 0.6, 0.4) == 0.15  # the floor after the kick
    assert walkable(0.3, 1.0, 0.4) == 0.3
    assert walkable(0.005, 0.0, 0.4) == 0.0  # a stop stays a stop
    assert walkable(-0.2, 0.0, 0.4) == -0.2  # reversing is not the robot's walk rule
    assert walkable(0.05, 1.0, 0.1) == 0.1  # never above the configured limit
