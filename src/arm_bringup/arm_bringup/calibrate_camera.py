"""Phase 1b core: check the camera extrinsic with a real measurement.

Needs a system-mode stack (use_ground_truth:=false) with a box on a docked robot.
Asks the depth pipeline where the box is and compares that with the simulator pose
(1 cm / 2 deg). In sim the extrinsic is authored in the URDF, so this is a
regression test of the whole camera -> world chain. Hardware calibration is separate.
"""

from __future__ import annotations

import math
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

from arm_bringup.geometry import yaw_of
from mission_interfaces.action import EstimatePartPose

POS_TOL = 0.01
YAW_TOL = 0.035


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Node('calibrate_camera')
    part = node.declare_parameter('part', 'part_box').value
    tf = Buffer()
    TransformListener(tf, node)
    client = ActionClient(node, EstimatePartPose, '/arm/estimate_part_pose')
    code = 1
    if client.wait_for_server(timeout_sec=20.0):
        send = client.send_goal_async(EstimatePartPose.Goal(part_id=part))
        rclpy.spin_until_future_complete(node, send)
        done = send.result().get_result_async()
        rclpy.spin_until_future_complete(node, done)
        res = done.result().result
        if res.success:
            truth = tf.lookup_transform('world', f'{part}_actual', rclpy.time.Time()).transform
            p = res.pose.pose.position
            pos = math.hypot(p.x - truth.translation.x, p.y - truth.translation.y)
            # A box looks the same after half a turn.
            d = yaw_of(res.pose.pose.orientation) - yaw_of(truth.rotation)
            yaw = abs((d + math.pi / 2) % math.pi - math.pi / 2)
            code = 0 if pos <= POS_TOL and yaw <= YAW_TOL else 1
            print(
                f'EXTRINSIC {"OK" if code == 0 else "FAIL"}: position error {pos * 1000:.1f} mm, '
                f'yaw error {math.degrees(yaw):.1f} deg'
            )
        else:
            print(f'EXTRINSIC FAIL: estimate failed ({res.failure_code})')
    else:
        print('EXTRINSIC FAIL: /arm/estimate_part_pose is not available')
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(code)
