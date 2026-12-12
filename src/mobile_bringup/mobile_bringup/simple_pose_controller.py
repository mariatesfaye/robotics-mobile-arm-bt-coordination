"""Diff-drive pose servo used when Nav2 is down, and as the inner loop
for dock fine-alignment.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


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


class SimplePoseController(Node):
    """Standalone node: subscribe goal pose stamped on ~/goal, drive cmd_vel."""

    def __init__(self) -> None:
        super().__init__('simple_pose_controller')
        self._servo = PoseServo()
        self._pose: Optional[Tuple[float, float, float]] = None
        self._goal: Optional[Tuple[float, float, float]] = None
        self._pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self._on_odom, 20)
        self.create_timer(0.05, self._tick)

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._pose = (p.x, p.y, yaw_from_quat(q.z, q.w))

    def set_goal(self, x: float, y: float, yaw: float) -> None:
        self._goal = (x, y, yaw)

    def _tick(self) -> None:
        if self._pose is None or self._goal is None:
            return
        twist, done, _ = self._servo.step(*self._pose, *self._goal)
        self._pub.publish(twist)
        if done:
            self._goal = None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimplePoseController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
