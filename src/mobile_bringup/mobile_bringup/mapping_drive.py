"""Drive a fixed loop through the cell for slam_toolbox, then save the map.

slam_toolbox starts its map at the robot, so the loop is driven relative to the start
pose and the saved origin is shifted to make the map frame equal the world frame.
"""

from __future__ import annotations

import re
import subprocess
import sys
from threading import Thread

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from mobile_bringup.base_motion import BaseMotion
from mobile_bringup.simple_pose_controller import PoseServo

START = (-3.0, 0.0)
LOOP = [
    (-1.2, 0.0), (-1.2, 1.2), (0.6, 1.2), (1.0, 2.8), (2.8, 2.8), (3.0, 1.3), (1.2, 1.2),
    (1.2, -1.2), (3.0, -1.3), (2.8, -2.8), (0.0, -2.8), (-3.0, -2.8), (-3.2, 1.2),
    (-3.2, 3.0), (-3.2, 0.0), (-1.2, 0.0),
]


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Node('mapping_drive', namespace='mobile')
    out = node.declare_parameter('out', '/tmp/cell').value
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    Thread(target=executor.spin, daemon=True).start()
    base = BaseMotion(node, 'mobile/base_link')
    servo = PoseServo(pos_tol=0.12, yaw_tol=10.0, lin_cap=0.45)
    code = 0
    for x, y in LOOP:

        def step(pose, goal=(x - START[0], y - START[1])) -> bool:
            twist, done, _ = servo.step(*pose, *goal, 0.0)
            base.send(twist)
            return done

        reached = base.loop(60.0, step)
        node.get_logger().info(f'({x}, {y}) {"reached" if reached else "TIMED OUT"}')
        code = code or int(not reached)
    code = code or subprocess.run(
        ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', out, '--ros-args',
         '-p', 'save_map_timeout:=20.0'],
        check=False,
    ).returncode
    if code == 0:
        with open(f'{out}.yaml', encoding='utf-8') as f:
            text = f.read()
        ox, oy = (float(v) for v in re.search(r'origin: \[([^,]+), ([^,]+),', text).groups())
        text = re.sub(
            r'origin: .*', f'origin: [{ox + START[0]:.3f}, {oy + START[1]:.3f}, 0.0]', text
        )
        text = re.sub(r'image: .*/', 'image: ', text)
        with open(f'{out}.yaml', 'w', encoding='utf-8') as f:
            f.write(text)
    rclpy.try_shutdown()
    sys.exit(code)
