"""Planar grasp geometry. No ROS imports, so it can be unit tested on any machine."""

from __future__ import annotations

import math
from typing import Tuple

Pose2 = Tuple[float, float, float]  # x, y, yaw


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(a: Pose2, b: Pose2) -> Pose2:
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def inverse(a: Pose2) -> Pose2:
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


def place_tcp(part: Pose2, grasp: Pose2, slot: Pose2) -> Pose2:
    """TCP pose that puts the part frame on the slot frame, given how it was grasped."""
    return compose(slot, compose(inverse(part), grasp))


def tool_down(yaw: float) -> Tuple[float, float, float, float]:
    """Quaternion (x, y, z, w): tool z points down, tool y (closing axis) at yaw + 90 deg."""
    # Rz(yaw) * Rx(pi); the sign flip of y does not matter for a symmetric gripper.
    return math.cos(yaw / 2.0), math.sin(yaw / 2.0), 0.0, 0.0


def held_envelope(below: float, margin: float) -> Tuple[float, float]:
    """(height, centre z) in the TCP frame of the space a held part may fill.

    `below` is how far the part reaches under the TCP. That is the height at which it was
    grasped above its support, so it is known without a model of the part.
    """
    top = 0.045  # up to the palm side of the fingers
    height = top + below + margin
    return height, below + margin - height / 2.0  # tool z points down
