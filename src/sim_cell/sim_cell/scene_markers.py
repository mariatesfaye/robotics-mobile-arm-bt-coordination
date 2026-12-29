"""Shows the parts, bins, shelf and obstacles in RViz.

Display only: the poses come from the simulator and no robot node reads /sim/markers.
"""

from __future__ import annotations

from typing import List

import rclpy
from geometry_msgs.msg import Pose
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

from sim_cell.cell_layout import DOCK_FRAME
from sim_cell.obstacles import CRATE, PERSON_RADIUS
from sim_cell.oracle_frames import POSE_INFO_ROS_TOPIC

BOX, CYLINDER = Marker.CUBE, Marker.CYLINDER
RED, BLUE, GREEN = (0.95, 0.2, 0.15), (0.15, 0.45, 1.0), (0.2, 0.85, 0.3)
WOOD, GREY = (0.55, 0.36, 0.17), (0.35, 0.35, 0.4)

# name: [(shape, size, offset in the model frame, colour)]. Same sizes as models/*/model.sdf.
MOVING = {
    'part_box': [(BOX, (0.08, 0.06, 0.05), (0, 0, 0), RED)],
    'part_cylinder': [(CYLINDER, (0.06, 0.06, 0.07), (0, 0, 0), BLUE)],
    'part_l_bracket': [
        (BOX, (0.10, 0.04, 0.04), (0.03, 0, 0), GREEN),
        (BOX, (0.04, 0.12, 0.04), (-0.03, 0.04, 0), GREEN),
    ],
    'person': [(CYLINDER, (2 * PERSON_RADIUS, 2 * PERSON_RADIUS, 1.7), (0, 0, 0.85), (1.0, 0.6, 0.1))],
}


def _bin(x: float, y: float):
    return [
        (BOX, (0.80, 0.50, 0.10), (x, y, 0.05), WOOD),
        (BOX, (0.80, 0.04, 0.20), (x, y + 0.22, 0.15), WOOD),
        (BOX, (0.80, 0.04, 0.20), (x, y - 0.22, 0.15), WOOD),
        (BOX, (0.04, 0.48, 0.20), (x + 0.38, y, 0.15), WOOD),
        (BOX, (0.04, 0.48, 0.20), (x - 0.38, y, 0.15), WOOD),
    ]


FIXED = [
    *_bin(-2.0, 2.15),
    *_bin(-0.4, 2.15),
    (BOX, (0.08, 0.8, 1.0), (3.30, 0, 0.5), GREY),
    (BOX, (0.28, 0.8, 0.04), (3.14, 0, 0.58), WOOD),
    (BOX, (0.5, 0.4, 0.01), (DOCK_FRAME['x'], DOCK_FRAME['y'], 0.005), (0.1, 0.55, 0.2)),
]


class SceneMarkers(Node):
    def __init__(self) -> None:
        super().__init__('scene_markers')
        self.declare_parameter('obstacles', False)
        self._fixed = list(FIXED)
        if self.get_parameter('obstacles').value:
            size = CRATE['size']
            self._fixed.append((BOX, size, (CRATE['x'], CRATE['y'], size[2] / 2), (0.9, 0.75, 0.1)))
        self._poses = {}
        self._pub = self.create_publisher(MarkerArray, '/sim/markers', 5)
        self.create_subscription(
            TFMessage,
            POSE_INFO_ROS_TOPIC,
            self._on_poses,
            QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.create_timer(0.2, self._publish)

    def _on_poses(self, msg: TFMessage) -> None:
        for t in msg.transforms:
            name = t.child_frame_id.split('/')[-1]
            if name in MOVING:
                pose = Pose()
                pose.position.x = t.transform.translation.x
                pose.position.y = t.transform.translation.y
                pose.position.z = t.transform.translation.z
                pose.orientation = t.transform.rotation
                self._poses[name] = pose

    def _publish(self) -> None:
        out = MarkerArray()
        self._add(out.markers, 'cell', Pose(), self._fixed)
        for name, pose in self._poses.items():
            self._add(out.markers, name, pose, MOVING[name])
        self._pub.publish(out)

    @staticmethod
    def _add(markers: List[Marker], name: str, pose: Pose, shapes) -> None:
        q = pose.orientation
        for i, (shape, size, offset, colour) in enumerate(shapes):
            m = Marker()
            m.header.frame_id = 'world'  # stamp 0: always use the latest transform
            m.ns, m.id, m.type = name, i, shape
            m.scale.x, m.scale.y, m.scale.z = (float(v) for v in size)
            m.color.r, m.color.g, m.color.b = colour
            m.color.a = 1.0
            # offset rotated by q
            ox, oy, oz = (float(v) for v in offset)
            tx, ty, tz = (
                2 * (q.y * oz - q.z * oy),
                2 * (q.z * ox - q.x * oz),
                2 * (q.x * oy - q.y * ox),
            )
            m.pose.position.x = pose.position.x + ox + q.w * tx + q.y * tz - q.z * ty
            m.pose.position.y = pose.position.y + oy + q.w * ty + q.z * tx - q.x * tz
            m.pose.position.z = pose.position.z + oz + q.w * tz + q.x * ty - q.y * tx
            m.pose.orientation = q
            markers.append(m)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SceneMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
