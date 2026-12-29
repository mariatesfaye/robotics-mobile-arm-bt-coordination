"""Internal dock action. Public name is served by the fault-injection proxy.

offset_x/y/yaw model an unnoticed docking bias: the robot aims at the shifted pose and
believes it docked correctly. The arm has to cope with it. dock_error is measured
against the pose the robot was aiming for. A bad docking is redone by backing out to
the approach point first, because a differential drive cannot slide sideways. If someone
stands in the way, the robot waits; after the timeout the behaviour tree tries again.
"""

from __future__ import annotations

import math

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from mission_interfaces.action import DockAtStation
from mobile_bringup.base_motion import BaseMotion
from mobile_bringup.poses import DOCK_TOLERANCE_M, NAMED_POSES
from mobile_bringup.simple_pose_controller import PoseServo


class DockServer(Node):
    def __init__(self) -> None:
        super().__init__('dock_server')
        self.declare_parameter('tolerance', DOCK_TOLERANCE_M)
        self.declare_parameter('timeout_sec', 45.0)
        ns = self.get_namespace().strip('/') or 'mobile'
        self.declare_parameter('base_frame', f'{ns}/base_link')
        self._tol = float(self.get_parameter('tolerance').value)
        self._timeout = float(self.get_parameter('timeout_sec').value)
        self._base = BaseMotion(self, self.get_parameter('base_frame').value)
        self._server = ActionServer(
            self,
            DockAtStation,
            '_internal/dock_at_station',
            execute_callback=self._execute,
            goal_callback=lambda _g: GoalResponse.ACCEPT,
            cancel_callback=lambda _g: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup(),
        )
        self.get_logger().info('Internal dock server ready')

    def _execute(self, goal_handle):
        req = goal_handle.request
        dock = NAMED_POSES['dock_pose']
        goal = (dock['x'] + req.offset_x, dock['y'] + req.offset_y, dock['yaw'] + req.offset_yaw)
        servo = PoseServo(pos_tol=0.03, yaw_tol=0.04, lin_cap=0.30, ang_cap=0.7)
        result = DockAtStation.Result()

        def canceled() -> bool:
            return goal_handle.is_cancel_requested

        def step(pose) -> bool:
            twist, done, dist = servo.step(*pose, *goal)
            self._base.send(twist)
            goal_handle.publish_feedback(DockAtStation.Feedback(dock_error=dist))
            return done

        if self._error(goal) > self._tol and self._base.near_station():
            self.get_logger().info('redocking from the approach point')
            self._base.back_out(canceled)
        self._base.loop(self._timeout, step, canceled)

        if canceled():
            result.failure_code = 'canceled'
            goal_handle.canceled()
            return result
        result.dock_error = self._error(goal)
        result.success = result.dock_error <= self._tol
        blocked = self._base.blocked
        result.failure_code = '' if result.success else 'dock_blocked' if blocked else 'dock_error'
        self.get_logger().info(f'dock error {result.dock_error:.3f} m')
        if result.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def _error(self, goal) -> float:
        pose = self._base.pose()
        return 999.0 if pose is None else math.hypot(pose[0] - goal[0], pose[1] - goal[1])


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DockServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
