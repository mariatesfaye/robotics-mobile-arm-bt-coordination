"""Publish UR5e joint commands to Fortress JointPositionController topics
and a ROS JointState for robot_state_publisher.
"""

from __future__ import annotations

from typing import List

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

from arm_bringup.ur5e_kinematics import HOME, JOINT_NAMES


class JointCommander(Node):
    def __init__(self) -> None:
        super().__init__('joint_commander')
        self._q = list(HOME)
        self._targets = list(HOME)
        self._js_pub = self.create_publisher(JointState, '/arm/joint_states', 10)
        self._cmd_pubs = [
            self.create_publisher(Float64, f'/arm/joint/{name}/cmd_pos', 10)
            for name in JOINT_NAMES
        ]
        self.create_subscription(JointState, '/arm/joint_command', self._on_cmd, 10)
        self.create_timer(0.02, self._tick)
        self.get_logger().info('UR5e joint commander ready')

    def _on_cmd(self, msg: JointState) -> None:
        if len(msg.position) >= 6:
            self._targets = [float(p) for p in msg.position[:6]]

    def _tick(self) -> None:
        alpha = 0.12
        self._q = [q + alpha * (t - q) for q, t in zip(self._q, self._targets)]
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = [f'arm/{n}' for n in JOINT_NAMES]
        js.position = self._q
        self._js_pub.publish(js)
        for pub, q in zip(self._cmd_pubs, self._q):
            m = Float64()
            m.data = float(q)
            pub.publish(m)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = JointCommander()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
