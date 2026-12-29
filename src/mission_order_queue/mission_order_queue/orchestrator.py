"""Phase 2 sequential client. Kept as a debug tool; the BT is the mission layer."""

from __future__ import annotations

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from mission_interfaces.action import (
    DockAtStation,
    EstimatePartPose,
    NavigateToNamedPose,
    PickAndPlace,
)
from mission_interfaces.msg import Order
from mission_interfaces.srv import LoadPart, PopOrder


class Orchestrator(Node):
    def __init__(self) -> None:
        super().__init__('orchestrator')
        self.declare_parameter('robot_id', 'mobile')
        self._robot = self.get_parameter('robot_id').value
        ns_m = f'/{self._robot}'
        self._nav = ActionClient(self, NavigateToNamedPose, f'{ns_m}/navigate_to_named_pose')
        self._dock = ActionClient(self, DockAtStation, f'{ns_m}/dock_at_station')
        self._est = ActionClient(self, EstimatePartPose, '/arm/estimate_part_pose')
        self._pp = ActionClient(self, PickAndPlace, '/arm/pick_and_place')
        self._pop = self.create_client(PopOrder, '/mission/pop_order')
        self._load = self.create_client(LoadPart, '/sim/load_part')
        self.create_timer(1.0, self._tick)
        self._busy = False

    def _tick(self) -> None:
        if self._busy:
            return
        if not self._pop.wait_for_service(timeout_sec=0.1):
            return
        self._busy = True
        req = PopOrder.Request()
        req.robot_id = self._robot
        future = self._pop.call_async(req)
        future.add_done_callback(self._on_pop)

    def _on_pop(self, future) -> None:
        res = future.result()
        if res is None or res.empty:
            self._busy = False
            return
        self.get_logger().info(f'Orchestrator processing {res.order.order_id}')
        self._run(res.order)

    def _send(self, client, goal):
        client.wait_for_server(timeout_sec=10.0)
        send = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send)
        gh = send.result()
        if gh is None or not gh.accepted:
            return None
        result_fut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, result_fut)
        return result_fut.result()

    def _run(self, order: Order) -> None:
        nav = NavigateToNamedPose.Goal()
        nav.pose_name = 'part_bin_A'
        nav.robot_id = self._robot
        self._send(self._nav, nav)
        loaded = self._load.call_async(
            LoadPart.Request(part_id=order.part_id, robot_id=self._robot)
        )
        rclpy.spin_until_future_complete(self, loaded)
        nav.pose_name = 'approach_dock'
        self._send(self._nav, nav)
        dock = DockAtStation.Goal()
        dock.robot_id = self._robot
        self._send(self._dock, dock)
        est = EstimatePartPose.Goal()
        est.part_id = order.part_id
        est_res = self._send(self._est, est)
        pp = PickAndPlace.Goal()
        pp.part_id = order.part_id
        pp.shelf_slot = order.shelf_slot
        if est_res is not None:
            pp.part_pose = est_res.result.pose
            pp.grasp_pose = est_res.result.grasp_pose
        self._send(self._pp, pp)
        nav.pose_name = 'staging'
        self._send(self._nav, nav)
        self._busy = False


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Orchestrator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
