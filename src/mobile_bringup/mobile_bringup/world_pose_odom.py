"""Publish wheel-style /odom from Fortress model poses (Pose_V bridge).

Used when the diff-drive plugin cannot command joints; VelocityControl moves
base_link and this node keeps Nav2, pose servo, and EKF fed.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage

from mobile_bringup.simple_pose_controller import yaw_from_quat


class WorldPoseOdom(Node):
    def __init__(self) -> None:
        super().__init__('world_pose_odom')
        self.declare_parameter('pose_topic', '/world/cell/pose/info')
        self.declare_parameter('model_name', 'mobile')
        self.declare_parameter('odom_topic', 'odom')
        self.declare_parameter('origin_x', -3.0)
        self.declare_parameter('origin_y', 0.0)
        self.declare_parameter('parent_frame', 'odom')
        self.declare_parameter('child_frame', 'mobile/base_link')
        topic = self.get_parameter('pose_topic').value
        self._model = str(self.get_parameter('model_name').value)
        self._ox = float(self.get_parameter('origin_x').value)
        self._oy = float(self.get_parameter('origin_y').value)
        self._parent = str(self.get_parameter('parent_frame').value)
        self._child = str(self.get_parameter('child_frame').value)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._pub = self.create_publisher(Odometry, self.get_parameter('odom_topic').value, 50)
        self._sub = self.create_subscription(TFMessage, topic, self._on_poses, qos)
        self._last: Optional[Tuple[float, float, float]] = None
        self.get_logger().info(
            f'world_pose_odom model={self._model} origin=({self._ox},{self._oy})'
        )

    def _on_poses(self, msg: TFMessage) -> None:
        for tr in msg.transforms:
            name = tr.child_frame_id.split('/')[-1]
            if name != self._model:
                continue
            x = tr.transform.translation.x - self._ox
            y = tr.transform.translation.y - self._oy
            qz = tr.transform.rotation.z
            qw = tr.transform.rotation.w
            yaw = yaw_from_quat(qz, qw)
            stamp = tr.header.stamp
            if stamp.sec == 0 and stamp.nanosec == 0:
                stamp = self.get_clock().now().to_msg()
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = self._parent
            odom.child_frame_id = self._child
            odom.pose.pose.position.x = x
            odom.pose.pose.position.y = y
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            if self._last is not None:
                dt = 0.02
                odom.twist.twist.linear.x = (x - self._last[0]) / dt
                odom.twist.twist.angular.z = (yaw - self._last[2]) / dt
            self._last = (x, y, yaw)
            self._pub.publish(odom)
            return


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WorldPoseOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()