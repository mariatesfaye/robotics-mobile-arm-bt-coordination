"""Publish odom -> base_link TF from bridged Gazebo wheel odometry (sim bringup)."""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class OdomTfBroadcaster(Node):
    def __init__(self) -> None:
        super().__init__('odom_tf_broadcaster')
        self.declare_parameter('odom_topic', 'odom')
        topic = self.get_parameter('odom_topic').value
        self._br = TransformBroadcaster(self)
        self.create_subscription(Odometry, topic, self._on_odom, 50)
        self.get_logger().info(f'odom TF from topic {topic}')

    def _on_odom(self, msg: Odometry) -> None:
        t = TransformStamped()
        t.header = msg.header
        if not t.header.frame_id:
            t.header.frame_id = 'odom'
        t.child_frame_id = msg.child_frame_id or 'mobile/base_link'
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self._br.sendTransform(t)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OdomTfBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()