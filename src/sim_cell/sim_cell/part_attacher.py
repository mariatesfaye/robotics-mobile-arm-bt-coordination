"""Attach parts to mobile payload, gripper, or a shelf slot.

Visual teleport uses gz/ign set_pose when the CLI is available; TF is always
updated so scoring does not depend on the simulator service.
"""

from __future__ import annotations

import math
import subprocess
from typing import Dict, Optional, Tuple

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from std_msgs.msg import String
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from sim_cell.cell_layout import SHELF_SLOTS
from sim_cell.oracle_frames import normalize_part_id


def _identity() -> Tuple[float, float, float, float, float, float, float]:
    return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)


class PartAttacher(Node):
    def __init__(self) -> None:
        super().__init__('part_attacher')
        self.declare_parameter('world', 'cell')
        self._world = self.get_parameter('world').get_parameter_value().string_value
        self._attachments: Dict[str, Tuple[str, Tuple[float, float, float, float, float, float, float]]] = {}
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._tf = TransformBroadcaster(self)
        self.create_subscription(String, '/sim/attach', self._on_attach, 10)
        self.create_subscription(String, '/sim/detach', self._on_detach, 10)
        self.create_timer(0.05, self._tick)
        self.get_logger().info('Part attacher ready')

    def _on_attach(self, msg: String) -> None:
        # "part_box,mobile" | "part_box,arm" | "part_box,shelf/slot_1"
        bits = [b.strip() for b in msg.data.split(',')]
        if len(bits) != 2:
            self.get_logger().warn(f'Bad attach: {msg.data}')
            return
        part, parent = bits
        if parent == 'mobile':
            self._attachments[part] = ('mobile/payload', (0.0, 0.0, 0.08, 0.0, 0.0, 0.0, 1.0))
        elif parent == 'mobile2':
            self._attachments[part] = ('mobile2/payload', (0.0, 0.0, 0.08, 0.0, 0.0, 0.0, 1.0))
        elif parent == 'arm':
            self._attachments[part] = ('arm/tool0', (0.0, 0.0, 0.04, 0.0, 0.0, 0.0, 1.0))
        else:
            self._attachments[part] = (parent, _identity())
        self.get_logger().info(f'Attach {part} -> {parent}')

    def _on_detach(self, msg: String) -> None:
        bits = [b.strip() for b in msg.data.split(',')]
        part = bits[0]
        slot = bits[1] if len(bits) > 1 else ''
        if slot.startswith('slot_') or slot.startswith('shelf/'):
            key = slot.split('/')[-1]
            pose = SHELF_SLOTS.get(key)
            if pose:
                yaw = pose['yaw']
                qz = math.sin(yaw / 2.0)
                qw = math.cos(yaw / 2.0)
                self._attachments[part] = (
                    'world',
                    (pose['x'], pose['y'], pose['z'] + 0.03, 0.0, 0.0, qz, qw),
                )
                self._try_set_pose(part, pose['x'], pose['y'], pose['z'] + 0.03)
                return
        self._attachments.pop(part, None)
        self.get_logger().info(f'Detach {part}')

    def _tick(self) -> None:
        now = self.get_clock().now().to_msg()
        for part, (parent, offset) in list(self._attachments.items()):
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = parent
            t.child_frame_id = normalize_part_id(part)
            ox, oy, oz, qx, qy, qz, qw = offset
            t.transform.translation.x = ox
            t.transform.translation.y = oy
            t.transform.translation.z = oz
            t.transform.rotation.x = qx
            t.transform.rotation.y = qy
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self._tf.sendTransform(t)
            if parent != 'world':
                try:
                    parent_in_world = self._tf_buffer.lookup_transform(
                        'world', parent, rclpy.time.Time()
                    )
                    wt = TransformStamped()
                    wt.header.stamp = now
                    wt.header.frame_id = 'world'
                    wt.child_frame_id = normalize_part_id(part)
                    # world->part = world->parent * parent->part (offset only in parent frame)
                    px = parent_in_world.transform.translation.x + ox
                    py = parent_in_world.transform.translation.y + oy
                    pz = parent_in_world.transform.translation.z + oz
                    wt.transform.translation.x = px
                    wt.transform.translation.y = py
                    wt.transform.translation.z = pz
                    wt.transform.rotation = parent_in_world.transform.rotation
                    self._tf.sendTransform(wt)
                except Exception:
                    pass
            if parent not in ('world',):
                try:
                    world = self._tf_buffer.lookup_transform('world', t.child_frame_id, rclpy.time.Time())
                    tr = world.transform.translation
                    self._try_set_pose(part, tr.x, tr.y, tr.z)
                except Exception:
                    pass

    def _try_set_pose(self, name: str, x: float, y: float, z: float) -> None:
        req = (
            f'pose: {{ name: "{name}", position: {{ x: {x}, y: {y}, z: {z} }} }}'
        )
        for cli in ('gz', 'ign'):
            try:
                subprocess.run(
                    [
                        cli,
                        'service',
                        '-s',
                        f'/world/{self._world}/set_pose',
                        '--reqtype',
                        'ignition.msgs.Pose',
                        '--reptype',
                        'ignition.msgs.Boolean',
                        '--timeout',
                        '50',
                        '--req',
                        req,
                    ],
                    check=False,
                    capture_output=True,
                    timeout=0.2,
                )
                return
            except (FileNotFoundError, subprocess.TimeoutExpired, OSError):
                continue


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PartAttacher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
