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
        self.declare_parameter('parent_frame', 'odom')
        self.declare_parameter('child_frame', 'mobile/base_link')
        topic = self.get_parameter('odom_topic').value
        self._parent = str(self.get_parameter('parent_frame').value)
        self._child = str(self.get_parameter('child_frame').value)
        self._br = TransformBroadcaster(self)
        self._count = 0
        self.create_subscription(Odometry, topic, self._on_odom, 50)
        self.get_logger().info(
            f'odom_tf_broadcaster: topic={topic} publish {self._parent} -> {self._child}'
        )

    def _on_odom(self, msg: Odometry) -> None:
        t = TransformStamped()
        t.header.stamp = msg.header.stamp if msg.header.stamp.sec or msg.header.stamp.nanosec else self.get_clock().now().to_msg()
        t.header.frame_id = self._parent
        t.child_frame_id = self._child
        t.transform.translation.x = msg.pose.pose.position.x
        t.transform.translation.y = msg.pose.pose.position.y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation = msg.pose.pose.orientation
        self._br.sendTransform(t)
        self._count += 1
        if self._count == 1:
            self.get_logger().info(
                f'first odom TF ({self._parent} -> {self._child}) from child_frame_id={msg.child_frame_id!r}'
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OdomTfBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()