"""NavigateToNamedPose: turns a mission-level name into a Nav2 goal in the map frame."""

from __future__ import annotations

import math
from threading import Event

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from mission_interfaces.action import NavigateToNamedPose
from mobile_bringup.base_motion import BaseMotion
from mobile_bringup.poses import NAMED_POSES, resolve


class NamedPoseServer(Node):
    def __init__(self) -> None:
        super().__init__('named_pose_server')
        self.declare_parameter('timeout_sec', 120.0)
        self.declare_parameter('nav2_startup_sec', 180.0)
        self._timeout = float(self.get_parameter('timeout_sec').value)
        self._robot = self.get_namespace().strip('/') or 'mobile'
        self._base = BaseMotion(self, f'{self._robot}/base_link')
        group = ReentrantCallbackGroup()
        self._nav = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=group)
        self._server = ActionServer(
            self,
            NavigateToNamedPose,
            'navigate_to_named_pose',
            execute_callback=self._execute,
            goal_callback=lambda _g: GoalResponse.ACCEPT,
            cancel_callback=lambda _g: CancelResponse.ACCEPT,
            callback_group=group,
        )
        self.get_logger().info(f'named poses via Nav2: {", ".join(sorted(NAMED_POSES))}')

    def _execute(self, goal_handle):
        name = goal_handle.request.pose_name
        result = NavigateToNamedPose.Result()
        try:
            result.success, result.message, result.path_length = self._go(
                goal_handle, resolve(name, self._robot)
            )
        except KeyError:
            result.message = f'unknown pose {name}'
        if result.success:
            goal_handle.succeed()
        elif goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            self.get_logger().warn(f'{name}: {result.message}')
            goal_handle.abort()
        return result

    def _go(self, goal_handle, pose):
        if self._base.near_station() and pose['x'] < 1.6:
            self._base.back_out(lambda: goal_handle.is_cancel_requested)
        if not self._nav.wait_for_server(
            timeout_sec=float(self.get_parameter('nav2_startup_sec').value)
        ):
            return False, 'Nav2 is not running', 0.0

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = pose['x']
        goal.pose.pose.position.y = pose['y']
        goal.pose.pose.orientation.z = math.sin(pose['yaw'] / 2.0)
        goal.pose.pose.orientation.w = math.cos(pose['yaw'] / 2.0)
        # Nav2 rejects goals while it is still activating.
        handle = None
        for _ in range(60):
            handle = self._wait(self._nav.send_goal_async(goal, feedback_callback=self._relay(goal_handle)))
            if handle is not None and handle.accepted:
                break
            self.get_clock().sleep_for(Duration(seconds=1.0))
        if handle is None or not handle.accepted:
            return False, 'Nav2 rejected the goal', 0.0

        done = Event()
        future = handle.get_result_async()
        future.add_done_callback(lambda _f: done.set())
        clock = self.get_clock()
        end = clock.now() + Duration(seconds=self._timeout)
        travelled, last = 0.0, self._base.pose()
        while not done.wait(0.1):
            now = self._base.pose()
            if now and last:
                travelled += math.hypot(now[0] - last[0], now[1] - last[1])
            last = now or last
            if goal_handle.is_cancel_requested or clock.now() > end:
                handle.cancel_goal_async()
                done.wait(10.0)
                self._base.stop()
                return False, 'canceled or timed out', travelled
        ok = future.result().status == GoalStatus.STATUS_SUCCEEDED
        return ok, 'ok' if ok else 'Nav2 could not reach the pose', travelled

    def _relay(self, goal_handle):
        def on_feedback(msg) -> None:
            goal_handle.publish_feedback(
                NavigateToNamedPose.Feedback(
                    distance_remaining=float(msg.feedback.distance_remaining),
                    pose_name=goal_handle.request.pose_name,
                )
            )

        return on_feedback

    @staticmethod
    def _wait(future, timeout: float = 30.0):
        done = Event()
        future.add_done_callback(lambda _f: done.set())
        return future.result() if done.wait(timeout) else None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NamedPoseServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
