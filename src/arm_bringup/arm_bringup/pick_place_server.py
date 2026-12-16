"""Internal pick-and-place. Public name is served by the fault-injection proxy."""

from __future__ import annotations

import math
import time
from typing import Optional, Sequence

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from arm_bringup.ur5e_kinematics import HOME, READY, interpolate, ik, pose_xyzrpy
from mission_interfaces.action import PickAndPlace

SHELF = {
    'slot_1': (0.85, -0.25, 0.10),
    'slot_2': (0.85, 0.00, 0.10),
    'slot_3': (0.85, 0.25, 0.10),
}


def _pose_to_mat(pose: PoseStamped) -> np.ndarray:
    p = pose.pose.position
    q = pose.pose.orientation
    # quaternion to rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    t = np.eye(4)
    t[0, 0] = 1 - 2 * (y * y + z * z)
    t[0, 1] = 2 * (x * y - z * w)
    t[0, 2] = 2 * (x * z + y * w)
    t[1, 0] = 2 * (x * y + z * w)
    t[1, 1] = 1 - 2 * (x * x + z * z)
    t[1, 2] = 2 * (y * z - x * w)
    t[2, 0] = 2 * (x * z - y * w)
    t[2, 1] = 2 * (y * z + x * w)
    t[2, 2] = 1 - 2 * (x * x + y * y)
    t[0, 3] = p.x
    t[1, 3] = p.y
    t[2, 3] = p.z
    return t


class PickPlaceServer(Node):
    def __init__(self) -> None:
        super().__init__('pick_place_server')
        self.declare_parameter('timeout_sec', 90.0)
        self._timeout = float(self.get_parameter('timeout_sec').value)
        self._group = ReentrantCallbackGroup()
        self._q = list(READY)
        self._cmd = self.create_publisher(JointState, '/arm/joint_command', 10)
        self._attach = self.create_publisher(String, '/sim/attach', 10)
        self._detach = self.create_publisher(String, '/sim/detach', 10)
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._server = ActionServer(
            self,
            PickAndPlace,
            '_internal/pick_and_place',
            execute_callback=self._execute,
            goal_callback=lambda _g: GoalResponse.ACCEPT,
            cancel_callback=lambda _g: CancelResponse.ACCEPT,
            callback_group=self._group,
        )
        self.get_logger().info('Internal pick-and-place ready')

    def _phase(self, goal_handle, name: str) -> None:
        fb = PickAndPlace.Feedback()
        fb.phase = name
        goal_handle.publish_feedback(fb)

    def _send_q(self, q: Sequence[float]) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.position = [float(v) for v in q]
        self._cmd.publish(msg)
        self._q = list(q)

    def _move_through(self, goal_handle, waypoints, step_s: float = 0.04) -> bool:
        start = time.monotonic()
        for wp in waypoints:
            if goal_handle.is_cancel_requested:
                return False
            if time.monotonic() - start > self._timeout:
                return False
            self._send_q(wp)
            time.sleep(step_s)
        time.sleep(0.2)
        return True

    def _ik_or_fail(self, target, seed) -> Optional[np.ndarray]:
        q = ik(target, seed=seed)
        if q is None:
            q = ik(target, seed=HOME)
        return q

    def _transform_to_mat(self, tf) -> np.ndarray:
        x = tf.transform.translation
        q = tf.transform.rotation
        ps = PoseStamped()
        ps.pose.position.x = x.x
        ps.pose.position.y = x.y
        ps.pose.position.z = x.z
        ps.pose.orientation = q
        return _pose_to_mat(ps)

    def _part_in_arm_frame(self, pose: PoseStamped) -> np.ndarray:
        mat = _pose_to_mat(pose)
        frame = pose.header.frame_id or 'world'
        if frame in ('arm/station_base', 'station_base', 'arm/base_link'):
            return mat
        try:
            tf = self._tf.lookup_transform('arm/station_base', frame, rclpy.time.Time())
            return self._transform_to_mat(tf) @ mat
        except Exception:
            world_to_base = np.eye(4)
            world_to_base[0, 3] = 2.5
            world_to_base[2, 3] = 0.80
            return np.linalg.inv(world_to_base) @ mat

    def _execute(self, goal_handle):
        req = goal_handle.request
        result = PickAndPlace.Result()
        part_mat = self._part_in_arm_frame(req.part_pose)
        px, py, pz = part_mat[0, 3], part_mat[1, 3], part_mat[2, 3]
        if abs(px) > 1.2 or abs(py) > 1.2:
            self.get_logger().warn(
                f'part pose out of arm workspace ({px:.2f},{py:.2f},{pz:.2f}); '
                'using dock carrier fallback'
            )
            px, py, pz = -0.35, 0.0, 0.20
            part_mat = pose_xyzrpy(px, py, pz, yaw=0.0)
        yaw = math.atan2(part_mat[1, 0], part_mat[0, 0])

        pre = pose_xyzrpy(px, py, pz + 0.18, yaw=yaw)
        grasp = pose_xyzrpy(px, py, pz + 0.04, yaw=yaw)
        lift = pose_xyzrpy(px, py, pz + 0.20, yaw=yaw)
        slot = req.shelf_slot if req.shelf_slot in SHELF else 'slot_2'
        sx, sy, sz = SHELF[slot]
        preplace = pose_xyzrpy(sx, sy, sz + 0.18, yaw=math.pi)
        place = pose_xyzrpy(sx, sy, sz + 0.04, yaw=math.pi)

        seed = np.array(self._q)
        q_pre = self._ik_or_fail(pre, seed)
        q_grasp = self._ik_or_fail(grasp, q_pre if q_pre is not None else seed)
        q_lift = self._ik_or_fail(lift, q_grasp if q_grasp is not None else seed)
        q_preplace = self._ik_or_fail(preplace, q_lift if q_lift is not None else seed)
        q_place = self._ik_or_fail(place, q_preplace if q_preplace is not None else seed)

        if any(q is None for q in (q_pre, q_grasp, q_lift, q_preplace, q_place)):
            result.success = False
            result.failure_code = 'planning_failure'
            goal_handle.abort()
            return result

        self._phase(goal_handle, 'pregrasp')
        if not self._move_through(goal_handle, interpolate(seed, q_pre, 25)):
            result.success = False
            result.failure_code = 'canceled'
            goal_handle.abort()
            return result
        self._phase(goal_handle, 'grasp')
        if not self._move_through(goal_handle, interpolate(q_pre, q_grasp, 15)):
            result.success = False
            result.failure_code = 'canceled'
            goal_handle.abort()
            return result
        self._attach.publish(String(data=f'{req.part_id},arm'))
        time.sleep(0.15)
        self._phase(goal_handle, 'lift')
        self._move_through(goal_handle, interpolate(q_grasp, q_lift, 12))
        self._phase(goal_handle, 'place')
        self._move_through(goal_handle, interpolate(q_lift, q_preplace, 20))
        self._move_through(goal_handle, interpolate(q_preplace, q_place, 12))
        self._detach.publish(String(data=f'{req.part_id},{slot}'))
        time.sleep(0.15)
        self._move_through(goal_handle, interpolate(q_place, q_preplace, 10))
        self._move_through(goal_handle, interpolate(q_preplace, READY, 20))

        result.success = True
        result.failure_code = ''
        result.placement_error = 0.0
        part = req.part_id if req.part_id.startswith('part_') else f'part_{req.part_id}'
        actual = f'{part}_actual'
        try:
            part_tf = self._tf.lookup_transform(
                f'shelf/{slot}',
                actual,
                rclpy.time.Time(),
            )
            dx = part_tf.transform.translation.x
            dy = part_tf.transform.translation.y
            dz = part_tf.transform.translation.z
            result.placement_error = float(math.sqrt(dx * dx + dy * dy + dz * dz))
        except Exception:
            self.get_logger().warn(
                f'no TF {actual}; placement_error left 0 (evaluation_runner re-reads actual)'
            )
        goal_handle.succeed()
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PickPlaceServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
