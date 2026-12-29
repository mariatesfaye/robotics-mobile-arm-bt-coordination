"""Moves the person of obstacles:=true and reports how close the robots came.

The robots are not told anything about the person: they only see the legs with their lidar.

/sim/block_dock (std_srvs/SetBool)  true: walk to the dock and stand there, false: walk on.
"""

from __future__ import annotations

import math
from typing import Dict, Tuple

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage

from mission_interfaces.msg import OrderResult
from sim_cell.obstacles import CRATE, DOCK_SIDE, DOCK_SPOT, WALK, must_yield, walk_velocity
from sim_cell.oracle_frames import POSE_INFO_ROS_TOPIC

PAUSE_SEC = 2.0  # at each end of the walk
PATIENCE_SEC = 2.0  # then the person turns round instead of waiting for the robot


class Pedestrian(Node):
    def __init__(self) -> None:
        super().__init__('pedestrian')
        self._pos: Dict[str, Tuple[float, float]] = {}
        self._next = 1
        self._block = False
        self._detour = []  # points to pass before the normal walk goes on
        self._idle_until = 0.0
        self._yield_since = None
        self._closest = {'person': math.inf, 'crate': math.inf}
        self._cmd = self.create_publisher(Twist, '/person/cmd_vel', 5)
        self.create_subscription(
            TFMessage,
            POSE_INFO_ROS_TOPIC,
            self._on_poses,
            QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self._report = self.create_publisher(Float32, '/sim/person_min_distance', 10)
        self.create_subscription(OrderResult, '/mission/order_result', self._on_result, 10)
        self.create_service(SetBool, '/sim/block_dock', self._on_block)
        self.create_timer(0.1, self._step)
        self.get_logger().info('Person and crate are in the cell')

    def _on_poses(self, msg: TFMessage) -> None:
        for t in msg.transforms:
            name = t.child_frame_id.split('/')[-1]
            if name in ('person', 'mobile', 'mobile2'):
                self._pos[name] = (t.transform.translation.x, t.transform.translation.y)
        person = self._pos.get('person')
        for robot in self._robots():
            if person:
                self._closest['person'] = min(self._closest['person'], math.dist(person, robot))
            self._closest['crate'] = min(
                self._closest['crate'], math.dist((CRATE['x'], CRATE['y']), robot)
            )

    def _robots(self):
        return [p for n, p in self._pos.items() if n != 'person']

    def _on_block(self, req: SetBool.Request, res: SetBool.Response):
        if req.data != self._block:
            self._detour = [DOCK_SIDE]
        self._block = req.data
        self._idle_until = 0.0
        res.success = True
        res.message = 'walking to the dock' if req.data else 'walking on'
        self.get_logger().info(res.message)
        return res

    def _step(self) -> None:
        person = self._pos.get('person')
        if person is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        velocity = (0.0, 0.0)
        if now >= self._idle_until:
            target = DOCK_SPOT if self._block else WALK[self._next]
            wanted = walk_velocity(person, self._detour[0] if self._detour else target)
            if wanted is None:
                if self._detour:
                    self._detour.pop(0)
                elif not self._block:
                    self._next = 1 - self._next
                    self._idle_until = now + PAUSE_SEC
            elif must_yield(person, wanted, self._robots()):
                self._yield_since = self._yield_since or now
                if not self._block and now - self._yield_since > PATIENCE_SEC:
                    self._next = 1 - self._next
                    self._yield_since = None
            else:
                self._yield_since = None
                velocity = wanted
        cmd = Twist()
        cmd.linear.x, cmd.linear.y = velocity
        self._cmd.publish(cmd)

    def _on_result(self, msg: OrderResult) -> None:
        self.get_logger().info(
            f'{msg.order_id}: closest distance between centres: '
            f'person {self._closest["person"]:.2f} m, crate {self._closest["crate"]:.2f} m'
        )
        self._report.publish(Float32(data=float(self._closest['person'])))
        self._closest = {'person': math.inf, 'crate': math.inf}


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Pedestrian()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
