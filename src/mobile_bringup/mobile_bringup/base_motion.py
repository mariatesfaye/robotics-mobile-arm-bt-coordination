"""Short motions close to the station that Nav2 is not meant for.

Uses the localized pose (map -> base_link from AMCL and the EKF), never the simulator.
If the lidar sees something in the way, the robot stands still until it is gone.
"""

from __future__ import annotations

import math
from typing import Callable, Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from mobile_bringup.poses import NAMED_POSES
from mobile_bringup.safety_zone import blocked
from mobile_bringup.simple_pose_controller import angle_diff, yaw_from_quat

Pose = Tuple[float, float, float]


class BaseMotion:
    def __init__(self, node: Node, base_frame: str) -> None:
        self._node = node
        self._base = base_frame
        self._cmd = node.create_publisher(Twist, 'cmd_vel', 10)
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, node)
        self._scan: Optional[LaserScan] = None
        self.blocked = False
        node.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)

    def _on_scan(self, msg: LaserScan) -> None:
        self._scan = msg

    def pose(self) -> Optional[Pose]:
        try:
            t = self._tf.lookup_transform('map', self._base, rclpy.time.Time()).transform
        except Exception:
            return None
        return t.translation.x, t.translation.y, yaw_from_quat(t.rotation.z, t.rotation.w)

    def send(self, twist: Twist) -> None:
        scan, pose = self._scan, self.pose()
        stop = bool(
            scan
            and pose
            and blocked(scan.ranges, scan.angle_min, scan.angle_increment, pose, twist.linear.x)
        )
        if stop != self.blocked:
            self._node.get_logger().info('way blocked, waiting' if stop else 'way free again')
            self.blocked = stop
        self._cmd.publish(Twist() if stop else twist)

    def stop(self) -> None:
        self._cmd.publish(Twist())

    def loop(self, timeout: float, step: Callable[[Pose], bool], canceled=lambda: False) -> bool:
        """Run step(pose) at 20 Hz of simulation time until it returns True."""
        clock = self._node.get_clock()
        end = clock.now() + Duration(seconds=timeout)
        ok = False
        self.blocked = False
        while rclpy.ok() and clock.now() < end and not canceled():
            pose = self.pose()
            if pose is not None and step(pose):
                ok = True
                break
            clock.sleep_for(Duration(seconds=0.05))
        self.stop()
        return ok

    def near_station(self) -> bool:
        pose = self.pose()
        return pose is not None and pose[0] > NAMED_POSES['approach_dock']['x'] + 0.25 and abs(pose[1]) < 0.6

    def back_out(self, canceled=lambda: False) -> bool:
        """Reverse away from the pedestal; Nav2 cannot plan out of its own inflation zone."""
        goal_x = NAMED_POSES['approach_dock']['x']

        def step(pose: Pose) -> bool:
            if pose[0] <= goal_x + 0.03:
                return True
            twist = Twist()
            twist.linear.x = -0.35
            # Steer the rear towards the approach point.
            heading = math.atan2(pose[1], pose[0] - (goal_x - 0.4))
            twist.angular.z = max(-0.5, min(0.5, 1.5 * angle_diff(heading, pose[2])))
            self.send(twist)
            return False

        return self.loop(30.0, step, canceled)
