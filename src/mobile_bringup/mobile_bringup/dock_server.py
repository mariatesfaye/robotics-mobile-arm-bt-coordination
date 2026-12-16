"""Internal dock action. Public name is served by the fault-injection proxy."""

from __future__ import annotations

import math
import time
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

from mission_interfaces.action import DockAtStation
from mobile_bringup.poses import DOCK_TOLERANCE_M, NAMED_POSES, pose_in_odom
from mobile_bringup.simple_pose_controller import PoseServo, yaw_from_quat


class DockServer(Node):
    def __init__(self) -> None:
        super().__init__('dock_server')
        self.declare_parameter('tolerance', DOCK_TOLERANCE_M)
        self.declare_parameter('timeout_sec', 45.0)
        self.declare_parameter('odom_origin_x', -3.0)
        self.declare_parameter('odom_origin_y', 0.0)
        ns = self.get_namespace().strip('/') or 'mobile'
        self.declare_parameter('base_frame', f'{ns}/base_link')
        self._tol = float(self.get_parameter('tolerance').value)
        self._timeout = float(self.get_parameter('timeout_sec').value)
        self._origin_x = float(self.get_parameter('odom_origin_x').value)
        self._origin_y = float(self.get_parameter('odom_origin_y').value)
        self._group = ReentrantCallbackGroup()
        self._pose: Optional[Tuple[float, float, float]] = None
        self._cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self._on_odom, 20)
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._servo = PoseServo(pos_tol=0.04, yaw_tol=0.06, lin_cap=0.18)
        self._server = ActionServer(
            self,
            DockAtStation,
            '_internal/dock_at_station',
            execute_callback=self._execute,
            goal_callback=lambda _g: GoalResponse.ACCEPT,
            cancel_callback=lambda _g: CancelResponse.ACCEPT,
            callback_group=self._group,
        )
        self.get_logger().info('Internal dock server ready')

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._pose = (p.x, p.y, yaw_from_quat(q.z, q.w))

    def _execute(self, goal_handle):
        req = goal_handle.request
        dock = pose_in_odom(NAMED_POSES['dock_pose'], self._origin_x, self._origin_y)
        gx = dock['x'] + req.offset_x
        gy = dock['y'] + req.offset_y
        gyaw = dock['yaw'] + req.offset_yaw
        start = time.monotonic()
        result = DockAtStation.Result()
        while time.monotonic() - start < self._timeout:
            if goal_handle.is_cancel_requested:
                self._cmd.publish(Twist())
                goal_handle.canceled()
                result.success = False
                result.failure_code = 'canceled'
                return result
            if self._pose is None:
                time.sleep(0.05)
                continue
            twist, done, dist = self._servo.step(*self._pose, gx, gy, gyaw)
            self._cmd.publish(twist)
            fb = DockAtStation.Feedback()
            fb.dock_error = dist
            goal_handle.publish_feedback(fb)
            if done:
                break
            time.sleep(0.05)
        self._cmd.publish(Twist())
        err = self._measure_error()
        result.dock_error = err
        result.success = err <= self._tol
        result.failure_code = '' if result.success else 'dock_error'
        if result.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def _measure_error(self) -> float:
        if self._pose is None:
            return 999.0
        try:
            t = self._tf.lookup_transform(
                'dock_frame',
                self.get_parameter('base_frame').value,
                rclpy.time.Time(),
            )
            dx = t.transform.translation.x
            dy = t.transform.translation.y
            return math.hypot(dx, dy)
        except Exception:
            dock = pose_in_odom(NAMED_POSES['dock_pose'], self._origin_x, self._origin_y)
            return math.hypot(self._pose[0] - dock['x'], self._pose[1] - dock['y'])


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DockServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
