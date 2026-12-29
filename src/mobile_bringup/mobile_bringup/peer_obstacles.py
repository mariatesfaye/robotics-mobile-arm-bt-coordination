"""Mark the other mobile robots as obstacles for this robot's Nav2.

The lidar scans between the low base and the tray, so it sees another robot only as four
thin posts, which is not enough to keep clear of it. Every robot already publishes its AMCL
pose in TF; this node turns the poses of the others into obstacle points for the costmaps.
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

# Half diagonal of the base plus 9 cm for pose error and motion. Nav2 adds its robot_radius.
RADIUS = 0.33


def ring(x: float, y: float, radius: float = RADIUS) -> list:
    """Filled disc of points, 5 cm apart like the costmap cells."""
    points = [(x, y, 0.2)]
    steps = math.ceil(radius / 0.08)
    for i in range(1, steps + 1):
        r = radius * i / steps
        n = math.ceil(2.0 * math.pi * r / 0.05)
        points += [
            (x + r * math.cos(2.0 * math.pi * k / n), y + r * math.sin(2.0 * math.pi * k / n), 0.2)
            for k in range(n)
        ]
    return points


class PeerObstacles(Node):
    def __init__(self) -> None:
        super().__init__('peer_obstacles')
        self._peers = [p for p in self.declare_parameter('peers', ['']).value if p]
        self._radius = float(self.declare_parameter('radius', RADIUS).value)
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._pub = self.create_publisher(PointCloud2, 'peers', 5)
        self.create_timer(0.2, self._tick)

    def _tick(self) -> None:
        points = []
        for peer in self._peers:
            try:
                t = self._tf.lookup_transform('map', f'{peer}/base_link', rclpy.time.Time())
            except TransformException:
                continue  # that robot is still starting
            points += ring(t.transform.translation.x, t.transform.translation.y, self._radius)
        if points:
            header = Header(frame_id='map', stamp=self.get_clock().now().to_msg())
            self._pub.publish(point_cloud2.create_cloud_xyz32(header, points))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PeerObstacles()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
