"""Diff-drive pose servo: the inner loop for dock fine-alignment."""

from __future__ import annotations

import math
from typing import Tuple

from geometry_msgs.msg import Twist


def yaw_from_quat(z: float, w: float) -> float:
    return math.atan2(2.0 * w * z, 1.0 - 2.0 * z * z)


def angle_diff(a: float, b: float) -> float:
    d = a - b
    while d > math.pi:
        d -= 2.0 * math.pi
    while d < -math.pi:
        d += 2.0 * math.pi
    return d


class PoseServo:
    def __init__(
        self,
        lin_gain: float = 0.8,
        ang_gain: float = 1.6,
        lin_cap: float = 0.35,
        ang_cap: float = 0.9,
        pos_tol: float = 0.06,
        yaw_tol: float = 0.08,
    ) -> None:
        self.lin_gain = lin_gain
        self.ang_gain = ang_gain
        self.lin_cap = lin_cap
        self.ang_cap = ang_cap
        self.pos_tol = pos_tol
        self.yaw_tol = yaw_tol

    def step(
        self,
        x: float,
        y: float,
        yaw: float,
        gx: float,
        gy: float,
        gyaw: float,
    ) -> Tuple[Twist, bool, float]:
        dx = gx - x
        dy = gy - y
        dist = math.hypot(dx, dy)
        heading = math.atan2(dy, dx)
        twist = Twist()
        if dist > self.pos_tol:
            h_err = angle_diff(heading, yaw)
            if abs(h_err) > 0.4:
                twist.angular.z = max(-self.ang_cap, min(self.ang_cap, self.ang_gain * h_err))
            else:
                twist.linear.x = max(-self.lin_cap, min(self.lin_cap, self.lin_gain * dist))
                twist.angular.z = max(-self.ang_cap, min(self.ang_cap, self.ang_gain * h_err))
            return twist, False, dist
        y_err = angle_diff(gyaw, yaw)
        if abs(y_err) > self.yaw_tol:
            twist.angular.z = max(-self.ang_cap, min(self.ang_cap, self.ang_gain * y_err))
            return twist, False, dist
        return twist, True, dist
