"""System mode: part pose and grasp from the station RGB-D camera only.

Never reads simulator poses. The camera bridge is lazy, so images are rendered
only while this node listens, which is only while an estimate is requested.
"""

from __future__ import annotations

import math
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionServer, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from mission_interfaces.action import EstimatePartPose
from part_perception.pca_pose import (
    depth_to_points,
    find_grasp,
    fit_pca_pose,
    quat_to_matrix,
    segment_part,
)


class DepthPoseServer(Node):
    def __init__(self) -> None:
        super().__init__('depth_pose_server')
        self.declare_parameter('depth_topic', '/arm/camera/depth_image')
        self.declare_parameter('info_topic', '/arm/camera/camera_info')
        self.declare_parameter('camera_frame', 'arm/camera_optical_frame')
        self.declare_parameter('image_timeout_sec', 240.0)  # real time, for a slow simulation
        self.declare_parameter('min_depth', 0.2)
        self.declare_parameter('max_depth', 2.5)
        self.declare_parameter('tray_z', 0.30)
        self.declare_parameter('fingertip_clearance', 0.012)
        self.declare_parameter('dock_x_range', [1.55, 2.35])
        self.declare_parameter('dock_y_range', [-0.40, 0.40])
        self._bridge = CvBridge()
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._server = ActionServer(
            self,
            EstimatePartPose,
            'estimate_part_pose',
            execute_callback=self._execute,
            goal_callback=lambda _g: GoalResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup(),
        )
        self.get_logger().info('Depth pose server on estimate_part_pose')

    def _p(self, name):
        return self.get_parameter(name).value

    def _capture(self):
        """One fresh depth image and its intrinsics, taken after the request.

        A short-lived node with its own executor does the listening: removing a
        subscription from a running multi-threaded executor can crash it.
        """
        got = {}
        asked = self.get_clock().now().nanoseconds
        node = rclpy.create_node('depth_capture', namespace=self.get_namespace())
        node.create_subscription(Image, self._p('depth_topic'), lambda m: got.update(depth=m), 5)
        node.create_subscription(CameraInfo, self._p('info_topic'), lambda m: got.update(info=m), 5)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        end = time.monotonic() + self._p('image_timeout_sec')
        try:
            while time.monotonic() < end:
                executor.spin_once(timeout_sec=0.2)
                if 'info' in got and 'depth' in got:
                    stamp = got['depth'].header.stamp
                    if stamp.sec * 10**9 + stamp.nanosec >= asked:
                        return got['depth'], got['info']
            return None
        finally:
            executor.remove_node(node)
            node.destroy_node()

    def _estimate(self):
        """Return (part_pose, grasp_pose, confidence) or a failure code."""
        frame = self._capture()
        if frame is None:
            return 'no_depth'
        depth = np.asarray(self._bridge.imgmsg_to_cv2(frame[0]))
        k = frame[1].k
        pts = depth_to_points(
            depth, k[0], k[4], k[2], k[5],
            max_depth=self._p('max_depth'), min_depth=self._p('min_depth'),
        )
        t = self._tf.lookup_transform('world', self._p('camera_frame'), rclpy.time.Time()).transform
        rot = quat_to_matrix(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w)
        world = pts @ rot.T + np.array([t.translation.x, t.translation.y, t.translation.z])
        tray = self._p('tray_z')
        part = segment_part(world, tray, self._p('dock_x_range'), self._p('dock_y_range'))
        fitted = fit_pca_pose(part) if part is not None else None
        if fitted is None:
            return 'no_cluster'
        xyz, axes, conf = fitted
        yaw = math.atan2(axes[1, 0], axes[0, 0])
        grasp = find_grasp(part, xyz, yaw)
        if grasp is None:
            return 'no_grasp'
        self.get_logger().info(
            f'part at ({xyz[0]:.3f}, {xyz[1]:.3f}) yaw {yaw:.2f}, '
            f'{(xyz[2] - tray) * 1000:.0f} mm tall, grasp width {grasp[3] * 1000:.0f} mm'
        )
        return (
            self._pose(xyz[0], xyz[1], (xyz[2] + tray) / 2, yaw),
            self._pose(grasp[0], grasp[1], tray + self._p('fingertip_clearance'), grasp[2]),
            conf,
        )

    def _pose(self, x, y, z, yaw) -> PoseStamped:
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = float(x), float(y), float(z)
        msg.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.orientation.w = math.cos(yaw / 2)
        return msg

    def _execute(self, goal_handle):
        result = EstimatePartPose.Result()
        try:
            out = self._estimate()
        except Exception as exc:
            out = f'estimate_error:{exc}'
        if isinstance(out, str):
            self.get_logger().warn(f'estimate failed: {out}')
            result.failure_code = out
            goal_handle.abort()
            return result
        result.pose, result.grasp_pose, result.confidence = out
        result.success = True
        goal_handle.succeed()
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DepthPoseServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
