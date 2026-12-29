"""Baseline: true part pose from TF world -> part_<id> (Fortress pose/info).

The baseline knows the true pose and the part model, so its grasp is a fixed
offset in the part frame.
"""

from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionServer, GoalResponse
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

from mission_interfaces.action import EstimatePartPose


TRAY_Z = 0.30
FINGERTIP_CLEARANCE = 0.012
# Grasp point along the part x axis; the fingers close along the part y axis.
GRASP_OFFSET_X = {'part_l_bracket': 0.04}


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
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        dx = GRASP_OFFSET_X.get(part, 0.0)
        grasp = PoseStamped()
        grasp.header = pose.header
        grasp.pose.position.x = pose.pose.position.x + dx * math.cos(yaw)
        grasp.pose.position.y = pose.pose.position.y + dx * math.sin(yaw)
        grasp.pose.position.z = TRAY_Z + FINGERTIP_CLEARANCE
        grasp.pose.orientation.z = math.sin(yaw / 2)
        grasp.pose.orientation.w = math.cos(yaw / 2)
        result.success = True
        result.pose = pose
        result.grasp_pose = grasp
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
    rclpy.try_shutdown()
