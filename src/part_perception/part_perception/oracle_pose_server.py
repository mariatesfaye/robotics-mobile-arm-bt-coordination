"""Baseline: part pose from TF world -> part_<id> (Fortress pose/info)."""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionServer, GoalResponse
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

from mission_interfaces.action import EstimatePartPose


class OraclePoseServer(Node):
    def __init__(self) -> None:
        super().__init__('oracle_pose_server')
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._server = ActionServer(
            self,
            EstimatePartPose,
            'estimate_part_pose',
            execute_callback=self._execute,
            goal_callback=lambda _g: GoalResponse.ACCEPT,
        )
        self.get_logger().info('Oracle pose server on estimate_part_pose')

    def _frame(self, part_id: str) -> str:
        if part_id.startswith('part'):
            return part_id if part_id.startswith('part_') else part_id
        return f'part_{part_id}'

    def _execute(self, goal_handle):
        result = EstimatePartPose.Result()
        frame = self._frame(goal_handle.request.part_id)
        try:
            t = self._tf.lookup_transform('world', frame, rclpy.time.Time())
        except Exception as exc:
            result.success = False
            result.failure_code = f'tf: {exc}'
            goal_handle.abort()
            return result
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = 'world'
        pose.pose.position.x = t.transform.translation.x
        pose.pose.position.y = t.transform.translation.y
        pose.pose.position.z = t.transform.translation.z
        pose.pose.orientation = t.transform.rotation
        result.success = True
        result.pose = pose
        result.confidence = 1.0
        result.failure_code = ''
        goal_handle.succeed()
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OraclePoseServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
