"""Baseline: part pose from TF world -> part_<id> (Fortress pose/info)."""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionServer, GoalResponse
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

from mission_interfaces.action import EstimatePartPose


def _normalize_part_id(part_id: str) -> str:
    name = part_id.split('/')[-1]
    if name.startswith('part_') or name.startswith('part'):
        return name
    return f'part_{name}'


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

    def _execute(self, goal_handle):
        result = EstimatePartPose.Result()
        part = _normalize_part_id(goal_handle.request.part_id)
        # Prefer Gazebo pose (actual); estimate frame can lag behind attach teleports.
        frames = [f'{part}_actual', part]
        t = None
        err = ''
        for frame in frames:
            try:
                t = self._tf.lookup_transform('world', frame, rclpy.time.Time())
                break
            except Exception as exc:
                err = str(exc)
        if t is None:
            exc = err or 'no frame'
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
