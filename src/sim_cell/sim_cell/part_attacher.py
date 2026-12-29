"""Part handling outside the robots' job.

/sim/load_part   puts a part on a waiting robot's tray, standing in for the person
                 or dispenser at the bin. The part is dropped just above the tray and
                 from then on only physics moves it: the tray carries it, the gripper
                 holds it by friction.
/sim/reset_parts puts every part back in its bin (between evaluation trials).

load_dx, load_dy and load_dyaw vary where the part lands on the tray.
"""

from __future__ import annotations

import math
import time
from threading import Event
from typing import Dict, Tuple

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from mission_interfaces.srv import LoadPart
from sim_cell.cell_layout import PART_HALF_HEIGHT, PART_SPAWNS, TRAY_Z, WORLD_NAME
from sim_cell.oracle_frames import POSE_INFO_ROS_TOPIC, normalize_part_id


class PartAttacher(Node):
    def __init__(self) -> None:
        super().__init__('part_attacher')
        for name in ('load_dx', 'load_dy', 'load_dyaw'):
            self.declare_parameter(name, 0.0)
        group = ReentrantCallbackGroup()
        self._poses: Dict[str, Tuple[float, float, float, float]] = {}
        self.create_subscription(
            TFMessage,
            POSE_INFO_ROS_TOPIC,
            self._on_poses,
            QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT),
            callback_group=group,
        )
        self._set_pose = self.create_client(
            SetEntityPose, f'/world/{WORLD_NAME}/set_pose', callback_group=group
        )
        self.create_service(LoadPart, '/sim/load_part', self._load, callback_group=group)
        self.create_service(Trigger, '/sim/reset_parts', self._reset, callback_group=group)
        self.get_logger().info('Part loader ready')

    def _on_poses(self, msg: TFMessage) -> None:
        for t in msg.transforms:
            tr, q = t.transform.translation, t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self._poses[t.child_frame_id.split('/')[-1]] = (tr.x, tr.y, tr.z, yaw)

    def _teleport(self, model: str, x: float, y: float, z: float, yaw: float) -> bool:
        if not self._set_pose.wait_for_service(timeout_sec=10.0):
            return False
        req = SetEntityPose.Request()
        req.entity = Entity(name=model, type=Entity.MODEL)
        req.pose.position.x, req.pose.position.y, req.pose.position.z = x, y, z
        req.pose.orientation.z = math.sin(yaw / 2)
        req.pose.orientation.w = math.cos(yaw / 2)
        for _ in range(4):  # a request can get lost between ROS 2 and Gazebo
            done = Event()
            future = self._set_pose.call_async(req)
            future.add_done_callback(lambda _f, d=done: d.set())
            if done.wait(5.0):
                return bool(future.result().success)
        return False

    def _to_bin(self, short_id: str) -> bool:
        s = PART_SPAWNS[short_id]
        return self._teleport(f'part_{short_id}', s['x'], s['y'], s['z'], s['yaw'])

    def _load(self, req: LoadPart.Request, res: LoadPart.Response):
        part = normalize_part_id(req.part_id)
        short = part[len('part_'):]
        base = self._poses.get(req.robot_id)
        if short not in PART_SPAWNS or part not in self._poses or base is None:
            res.message = f'unknown part {part} or robot {req.robot_id}'
            self.get_logger().error(res.message)
            return res
        # A part left over from a failed order goes back to the bin first.
        for other in PART_SPAWNS:
            p = self._poses.get(f'part_{other}')
            if other != short and p and p[2] > 0.25 and math.dist(p[:2], base[:2]) < 0.3:
                self._to_bin(other)
        dx, dy, dyaw = (
            float(self.get_parameter(n).value) for n in ('load_dx', 'load_dy', 'load_dyaw')
        )
        c, s = math.cos(base[3]), math.sin(base[3])
        x, y = base[0] + c * dx - s * dy, base[1] + s * dx + c * dy
        z = TRAY_Z + PART_HALF_HEIGHT[short] + 0.005
        # The world runs the callback thread; wait for the simulator to show the part on the tray.
        if self._teleport(part, x, y, z, base[3] + dyaw):
            deadline = time.monotonic() + 15.0
            while time.monotonic() < deadline:
                p = self._poses[part]
                if math.dist(p[:2], (x, y)) < 0.03 and abs(p[2] - z) < 0.02:
                    res.success = True
                    res.message = f'{part} on {req.robot_id}'
                    self.get_logger().info(res.message)
                    return res
                time.sleep(0.05)
        res.message = f'{part} did not land on {req.robot_id}'
        self.get_logger().error(res.message)
        return res

    def _reset(self, _req: Trigger.Request, res: Trigger.Response):
        present = [p for p in PART_SPAWNS if f'part_{p}' in self._poses]
        res.success = bool(present) and all([self._to_bin(p) for p in present])
        res.message = ', '.join(present)
        return res


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PartAttacher()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
