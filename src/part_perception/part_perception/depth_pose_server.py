"""System mode: 6-DOF pose from the station RGB-D camera.

EKF/SLAM are Lab 2. This node is the depth cluster + PCA contribution.
"""

from __future__ import annotations

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseStamped, Quaternion
from rclpy.action import ActionServer, GoalResponse
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from mission_interfaces.action import EstimatePartPose
from part_perception.pca_pose import depth_to_points, fit_pca_pose


def _rot_to_quat(r: np.ndarray) -> Quaternion:
    m = r
    t = np.trace(m)
    q = Quaternion()
    if t > 0:
        s = 0.5 / np.sqrt(t + 1.0)
        q.w = 0.25 / s
        q.x = (m[2, 1] - m[1, 2]) * s
        q.y = (m[0, 2] - m[2, 0]) * s
        q.z = (m[1, 0] - m[0, 1]) * s
    else:
        q.w = 1.0
    return q


class DepthPoseServer(Node):
    def __init__(self) -> None:
        super().__init__('depth_pose_server')
        self.declare_parameter('depth_topic', '/arm/camera/depth_image')
        self.declare_parameter('info_topic', '/arm/camera/camera_info')
        self.declare_parameter('camera_frame', 'arm/camera_link')
        self._bridge = CvBridge()
        self._depth = None
        self._info = None
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self.create_subscription(Image, self.get_parameter('depth_topic').value, self._on_depth, 5)
        self.create_subscription(CameraInfo, self.get_parameter('info_topic').value, self._on_info, 5)
        self._server = ActionServer(
            self,
            EstimatePartPose,
            'estimate_part_pose',
            execute_callback=self._execute,
            goal_callback=lambda _g: GoalResponse.ACCEPT,
        )
        self.get_logger().info('Depth pose server on estimate_part_pose')

    def _on_depth(self, msg: Image) -> None:
        try:
            self._depth = self._bridge.imgmsg_to_cv2(msg)
        except Exception:
            self._depth = None

    def _on_info(self, msg: CameraInfo) -> None:
        self._info = msg

    def _execute(self, goal_handle):
        result = EstimatePartPose.Result()
        if self._depth is None or self._info is None:
            result.success = False
            result.failure_code = 'no_depth'
            goal_handle.abort()
            return result
        k = self._info.k
        fx, fy, cx, cy = k[0], k[4], k[2], k[5]
        pts = depth_to_points(np.asarray(self._depth), fx, fy, cx, cy)
        fitted = fit_pca_pose(pts)
        if fitted is None:
            result.success = False
            result.failure_code = 'no_cluster'
            goal_handle.abort()
            return result
        xyz, rot, conf = fitted
        pose_cam = Pose()
        pose_cam.position.x, pose_cam.position.y, pose_cam.position.z = (float(v) for v in xyz)
        pose_cam.orientation = _rot_to_quat(rot)

        stamped = PoseStamped()
        stamped.header.stamp = self.get_clock().now().to_msg()
        stamped.header.frame_id = 'arm/station_base'
        try:
            tf = self._tf.lookup_transform(
                'arm/station_base',
                self.get_parameter('camera_frame').value,
                rclpy.time.Time(),
            )
            # Translate only if rotation is identity-ish; still apply translation.
            stamped.pose.position.x = tf.transform.translation.x + pose_cam.position.x
            stamped.pose.position.y = tf.transform.translation.y + pose_cam.position.y
            stamped.pose.position.z = tf.transform.translation.z + pose_cam.position.z
            stamped.pose.orientation = pose_cam.orientation
        except Exception:
            stamped.header.frame_id = self.get_parameter('camera_frame').value
            stamped.pose = pose_cam
        result.success = True
        result.pose = stamped
        result.confidence = float(conf)
        result.failure_code = ''
        goal_handle.succeed()
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DepthPoseServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
