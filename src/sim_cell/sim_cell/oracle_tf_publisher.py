"""Broadcast Fortress part poses.

Always: world -> part_<id>_actual  (placement scoring, system and baseline)
Only if use_ground_truth: world -> part_<id>  (baseline estimate)

gz.msgs.Pose_V is bridged to tf2_msgs/TFMessage on /world/cell/pose/info.
Gazebo Classic get_entity_state is not used.
"""

from typing import List

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformBroadcaster

from sim_cell.oracle_frames import (
    POSE_INFO_ROS_TOPIC,
    POSE_INFO_ROS_TYPE,
    assert_consumer_matches_bridge,
    frames_to_broadcast,
    is_part_entity,
)


class OracleTfPublisher(Node):
    def __init__(self) -> None:
        super().__init__('oracle_tf_publisher')
        self.declare_parameter('pose_topic', POSE_INFO_ROS_TOPIC)
        self.declare_parameter('parent_frame', 'world')
        self.declare_parameter('use_ground_truth', True)
        self._parent = self.get_parameter('parent_frame').get_parameter_value().string_value
        self._publish_estimate = bool(self.get_parameter('use_ground_truth').value)
        topic = self.get_parameter('pose_topic').get_parameter_value().string_value
        try:
            mapped = assert_consumer_matches_bridge()
        except Exception as exc:
            mapped = f'(bridge check skipped: {exc})'
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._sub = self.create_subscription(TFMessage, topic, self._on_poses, qos)
        self._tf = TransformBroadcaster(self)
        self.get_logger().info(
            f'resolved Pose_V subscription ROS topic={topic} type={POSE_INFO_ROS_TYPE} '
            f'(must equal bridge.yaml ros_topic_name={mapped}); '
            f'estimate_tf={self._publish_estimate}'
        )

    def _on_poses(self, msg: TFMessage) -> None:
        out: List[TransformStamped] = []
        now = self.get_clock().now().to_msg()
        for t in msg.transforms:
            child = t.child_frame_id.split('/')[-1]
            if not is_part_entity(child):
                continue
            for frame in frames_to_broadcast(child, self._publish_estimate):
                stamped = TransformStamped()
                stamped.header.stamp = now
                stamped.header.frame_id = self._parent
                stamped.child_frame_id = frame
                stamped.transform = t.transform
                out.append(stamped)
        if out:
            self._tf.sendTransform(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OracleTfPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
