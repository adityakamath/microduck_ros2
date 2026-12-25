"""Microduck's four stick modes in ROS Joy's left/up-positive convention."""

from dataclasses import dataclass


@dataclass
class HeldButton:

    since: float | None = None
    fired: int = 0

    def update(self, down, now, thresholds):
        if not down:
            elapsed = None if self.since is None else now - self.since
            tap = elapsed is not None and elapsed < thresholds[0]
            self.since = None
            self.fired = 0
            return tap, ()
        if self.since is None:
            self.since = now
        reached = []
        while self.fired < len(thresholds) and now - self.since >= thresholds[self.fired]:
            reached.append(self.fired)
            self.fired += 1
        return False, reached


def pad_targets(mode, lx, ly, rx, ry):
    """Return normalized forward/left/yaw, shaped head radians, and body height/roll."""

    def shape(values):
        return tuple(2.5 * (0.4 * value + 0.6 * value**3) for value in values)

    if mode == 'head':
        return (0.0, 0.0, 0.0), shape((ry, -ly, lx, -rx)), None
    if mode == 'head_drive':
        return (ly, 0.0, lx), shape((0.0, -ry, rx, 0.0)), None
    if mode == 'body':
        return (
            (0.0, 0.0, 0.0),
            shape((0.0, -ry, rx, 0.0)),
            (ly * (0.010 if ly >= 0 else 0.025), -lx * 0.26),
        )
    return (ly, lx, rx), None, None
