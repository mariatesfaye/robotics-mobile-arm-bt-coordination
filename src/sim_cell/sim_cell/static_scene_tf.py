"""Static cell frames: dock, shelf slots, map identity, bin."""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster

from sim_cell.cell_layout import BIN, DOCK_FRAME, SHELF_SLOTS


def _yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class StaticSceneTf(Node):
    def __init__(self) -> None:
        super().__init__('static_scene_tf')
        self._tf = StaticTransformBroadcaster(self)
        stamps = []
        stamps.append(self._tf_xyz('world', 'map', 0, 0, 0, 0))
        stamps.append(
            self._tf_xyz(
                'world',
                'dock_frame',
                DOCK_FRAME['x'],
                DOCK_FRAME['y'],
                DOCK_FRAME['z'],
                DOCK_FRAME['yaw'],
            )
        )
        stamps.append(self._tf_xyz('world', 'bin_frame', BIN['x'], BIN['y'], BIN['z'], 0.0))
        for name, pose in SHELF_SLOTS.items():
            stamps.append(
                self._tf_xyz(
                    'world',
                    f'shelf/{name}',
                    pose['x'],
                    pose['y'],
                    pose['z'],
                    pose['yaw'],
                )
            )
        self._tf.sendTransform(stamps)
        self.get_logger().info(f'Published {len(stamps)} static scene frames')

    def _tf_xyz(self, parent, child, x, y, z, yaw) -> TransformStamped:
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x = float(x)
        t.transform.translation.y = float(y)
        t.transform.translation.z = float(z)
        qx, qy, qz, qw = _yaw_to_quat(yaw)
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        return t


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StaticSceneTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
