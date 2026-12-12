"""NavigateToNamedPose: Nav2 if live, otherwise the pose servo."""

from __future__ import annotations

import math
import time
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from mission_interfaces.action import NavigateToNamedPose
from mobile_bringup.poses import NAMED_POSES
from mobile_bringup.simple_pose_controller import PoseServo, yaw_from_quat


class NamedPoseServer(Node):
    def __init__(self) -> None:
        super().__init__('named_pose_server')
        self.declare_parameter('use_nav2', True)
        self.declare_parameter('timeout_sec', 90.0)
        self._use_nav2 = self.get_parameter('use_nav2').value
        self._timeout = float(self.get_parameter('timeout_sec').value)
        self._group = ReentrantCallbackGroup()
        self._pose: Optional[Tuple[float, float, float]] = None
        self._cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', self._on_odom, 20)
        self._nav_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose', callback_group=self._group
        )
        self._servo = PoseServo()
        self._server = ActionServer(
            self,
            NavigateToNamedPose,
            'navigate_to_named_pose',
            execute_callback=self._execute,
            goal_callback=lambda _g: GoalResponse.ACCEPT,
            cancel_callback=lambda _g: CancelResponse.ACCEPT,
            callback_group=self._group,
        )
        self.get_logger().info('Named pose server ready')

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._pose = (p.x, p.y, yaw_from_quat(q.z, q.w))

    def _lookup(self, name: str):
        if name not in NAMED_POSES:
            raise KeyError(name)
        return NAMED_POSES[name]

    async def _execute(self, goal_handle):
        name = goal_handle.request.pose_name
        result = NavigateToNamedPose.Result()
        try:
            pose = self._lookup(name)
        except KeyError:
            result.success = False
            result.message = f'unknown pose {name}'
            goal_handle.abort()
            return result

        if self._use_nav2 and self._nav_client.wait_for_server(timeout_sec=0.5):
            ok, dist = await self._nav2(goal_handle, pose)
        else:
            ok, dist = self._servo_to(goal_handle, pose)

        result.success = ok
        result.path_length = dist
        result.message = 'ok' if ok else 'failed'
        if ok:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    async def _nav2(self, goal_handle, pose) -> Tuple[bool, float]:
        target = PoseStamped()
        target.header.frame_id = 'map'
        target.header.stamp = self.get_clock().now().to_msg()
        target.pose.position.x = pose['x']
        target.pose.position.y = pose['y']
        target.pose.orientation.z = math.sin(pose['yaw'] / 2.0)
        target.pose.orientation.w = math.cos(pose['yaw'] / 2.0)
        goal = NavigateToPose.Goal()
        goal.pose = target
        send = self._nav_client.send_goal_async(goal)
        wrapped = await send
        if not wrapped.accepted:
            return False, 0.0
        res = await wrapped.get_result_async()
        return res.status == 4, 0.0  # STATUS_SUCCEEDED

    def _servo_to(self, goal_handle, pose) -> Tuple[bool, float]:
        start = time.monotonic()
        gx, gy, gyaw = pose['x'], pose['y'], pose['yaw']
        travelled = 0.0
        last = self._pose
        while time.monotonic() - start < self._timeout:
            if goal_handle.is_cancel_requested:
                self._cmd.publish(Twist())
                goal_handle.canceled()
                return False, travelled
            if self._pose is None:
                time.sleep(0.05)
                continue
            twist, done, dist = self._servo.step(*self._pose, gx, gy, gyaw)
            self._cmd.publish(twist)
            fb = NavigateToNamedPose.Feedback()
            fb.distance_remaining = dist
            fb.pose_name = goal_handle.request.pose_name
            goal_handle.publish_feedback(fb)
            if last:
                travelled += math.hypot(self._pose[0] - last[0], self._pose[1] - last[1])
            last = self._pose
            if done:
                self._cmd.publish(Twist())
                return True, travelled
            time.sleep(0.05)
        self._cmd.publish(Twist())
        return False, travelled


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NamedPoseServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
