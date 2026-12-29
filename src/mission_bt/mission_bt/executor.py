"""BT executor. Depends only on mission_interfaces — never on fault_injection."""

from __future__ import annotations

import os
import time
from typing import Dict, Optional

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from mission_bt.engine import Status, parse_tree
from mission_interfaces.action import (
    DockAtStation,
    EstimatePartPose,
    NavigateToNamedPose,
    PickAndPlace,
)
from mission_interfaces.msg import Order, OrderResult
from mission_interfaces.srv import LoadPart, PopOrder, SetStationBusy


class BtExecutor(Node):
    def __init__(self) -> None:
        super().__init__('bt_executor')
        self.declare_parameter('tree_file', 'process_order.xml')
        self.declare_parameter('robot_id', 'mobile')
        self.declare_parameter('dock_offset_x', 0.0)
        self.declare_parameter('dock_offset_y', 0.0)
        self.declare_parameter('dock_offset_yaw', 0.0)
        self._robot = self.get_parameter('robot_id').value
        tree_file = self.get_parameter('tree_file').value
        if not os.path.isabs(tree_file):
            share = get_package_share_directory('mission_bt')
            tree_file = os.path.join(share, 'trees', tree_file)
        with open(tree_file, 'r', encoding='utf-8') as f:
            xml = f.read()
        self._tree = parse_tree(xml, self._action_map())
        ns = f'/{self._robot}'
        self._timer_group = MutuallyExclusiveCallbackGroup()
        self._bt_group = ReentrantCallbackGroup()
        self._nav = ActionClient(
            self,
            NavigateToNamedPose,
            f'{ns}/navigate_to_named_pose',
            callback_group=self._bt_group,
        )
        self._dock = ActionClient(
            self,
            DockAtStation,
            f'{ns}/dock_at_station',
            callback_group=self._bt_group,
        )
        self._est = ActionClient(
            self,
            EstimatePartPose,
            '/arm/estimate_part_pose',
            callback_group=self._bt_group,
        )
        self._pp = ActionClient(
            self,
            PickAndPlace,
            '/arm/pick_and_place',
            callback_group=self._bt_group,
        )
        self._pop = self.create_client(
            PopOrder, '/mission/pop_order', callback_group=self._bt_group
        )
        self._mutex = self.create_client(
            SetStationBusy, '/mission/set_station_busy', callback_group=self._bt_group
        )
        self._load = self.create_client(
            LoadPart, '/sim/load_part', callback_group=self._bt_group
        )
        self._results = self.create_publisher(OrderResult, '/mission/order_result', 10)
        self._busy = False
        self.create_timer(1.0, self._poll, callback_group=self._timer_group)
        self.get_logger().info(f'BT executor robot={self._robot} tree={tree_file}')

    def _action_map(self):
        return {
            'NavigateToNamedPose': self._act_nav,
            'DockAtStation': self._act_dock,
            'EstimatePose': self._act_estimate,
            'PickAndPlace': self._act_pick,
            'LoadPartAtBin': self._act_load,
            'LogFault': self._act_log_fault,
            'RedockOrRefreshPose': self._act_redock,
            'ReportOrderComplete': self._act_report,
            'AcquireStation': self._act_acquire,
            'ReleaseStation': self._act_release,
        }

    def _poll(self) -> None:
        if self._busy:
            return
        if not self._pop.wait_for_service(timeout_sec=0.05):
            return
        req = PopOrder.Request()
        req.robot_id = self._robot
        future = self._pop.call_async(req)
        self._busy = True
        future.add_done_callback(self._on_order)

    def _on_order(self, future) -> None:
        res = future.result()
        if res is None or res.empty:
            self._busy = False
            return
        # Run on the executor thread (not a daemon thread) so action/service futures get spin_once.
        self._run_tree(res.order)

    def _run_tree(self, order: Order) -> None:
        self.get_logger().info(f'ProcessOrder {order.order_id} part={order.part_id}')
        bb: Dict = {
            'order': order,
            'grasp_attempts': 0,
            'dock_attempts': 0,
            'part_pose': None,
            'grasp_pose': None,
            'holds_station': False,
            'success': False,
            'failure_code': '',
            'dock_error': 0.0,
            'placement_error': 0.0,
            'start': self.get_clock().now(),
        }
        try:
            status = self._tree.tick(bb)
            bb['success'] = status == Status.SUCCESS
            if not bb['success'] and not bb['failure_code']:
                bb['failure_code'] = 'tree_failure'
        except Exception as exc:
            bb['success'] = False
            bb['failure_code'] = f'exception:{exc}'
            self.get_logger().error(str(exc))
        if bb['holds_station']:
            self._act_release(bb)  # safety net: never leave the station locked
        self._publish_result(bb)
        self._busy = False

    def _wait_future(self, future, timeout: float):
        """Block until future completes.

        Do not call spin_once here: this node runs under MultiThreadedExecutor and
        nested spinning corrupts action-client wait sets.
        """
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if future.done():
                try:
                    return future.result()
                except Exception:
                    return None
            time.sleep(0.05)
        return None

    def _call_action(self, client, goal, timeout=900.0):
        # Wall-clock guard only. The action servers have their own simulation-time limits.
        if not client.wait_for_server(timeout_sec=60.0):
            return None
        send = client.send_goal_async(goal)
        gh = self._wait_future(send, timeout)
        if gh is None or not gh.accepted:
            return None
        result_fut = gh.get_result_async()
        return self._wait_future(result_fut, timeout)

    def _act_nav(self, bb: Dict) -> Status:
        attrs = bb.get('_node_attrs', {})
        goal = NavigateToNamedPose.Goal()
        goal.pose_name = attrs.get('pose_name', 'staging')
        goal.robot_id = self._robot
        pose = goal.pose_name
        self.get_logger().info(f'NavigateToNamedPose -> {pose}')
        wrapped = self._call_action(self._nav, goal)
        if wrapped is None:
            bb['failure_code'] = 'navigate_failed'
            self.get_logger().error(f'navigate_to_named_pose({pose}) unreachable or timed out')
            return Status.FAILURE
        if not wrapped.result.success:
            bb['failure_code'] = 'navigate_failed'
            self.get_logger().error(
                f'navigate_to_named_pose({pose}) failed: {wrapped.result.message}'
            )
            return Status.FAILURE
        return Status.SUCCESS

    def _dock_goal(self) -> DockAtStation.Goal:
        goal = DockAtStation.Goal()
        goal.robot_id = self._robot
        goal.offset_x = float(self.get_parameter('dock_offset_x').value)
        goal.offset_y = float(self.get_parameter('dock_offset_y').value)
        goal.offset_yaw = float(self.get_parameter('dock_offset_yaw').value)
        return goal

    def _act_dock(self, bb: Dict) -> Status:
        bb['dock_attempts'] = int(bb.get('dock_attempts', 0)) + 1
        wrapped = self._call_action(self._dock, self._dock_goal())
        if wrapped is None:
            bb['failure_code'] = 'dock_error'
            return Status.FAILURE
        bb['dock_error'] = wrapped.result.dock_error
        if not wrapped.result.success:
            bb['failure_code'] = wrapped.result.failure_code or 'dock_error'
            return Status.FAILURE
        return Status.SUCCESS

    def _act_estimate(self, bb: Dict) -> Status:
        order: Order = bb['order']
        goal = EstimatePartPose.Goal()
        goal.part_id = order.part_id
        wrapped = self._call_action(self._est, goal)
        if wrapped is None or not wrapped.result.success:
            bb['failure_code'] = 'estimate_failed'
            return Status.FAILURE
        bb['part_pose'] = wrapped.result.pose
        bb['grasp_pose'] = wrapped.result.grasp_pose
        return Status.SUCCESS

    def _act_pick(self, bb: Dict) -> Status:
        bb['grasp_attempts'] = int(bb.get('grasp_attempts', 0)) + 1
        order: Order = bb['order']
        goal = PickAndPlace.Goal()
        goal.part_id = order.part_id
        goal.shelf_slot = order.shelf_slot
        if bb.get('part_pose') is not None:
            goal.part_pose = bb['part_pose']
            goal.grasp_pose = bb['grasp_pose']
        wrapped = self._call_action(self._pp, goal)
        if wrapped is None or not wrapped.result.success:
            bb['failure_code'] = (
                wrapped.result.failure_code if wrapped is not None else 'grasp_slip'
            )
            return Status.FAILURE
        bb['placement_error'] = wrapped.result.placement_error
        return Status.SUCCESS

    def _act_load(self, bb: Dict) -> Status:
        order: Order = bb['order']
        res = None
        if self._load.wait_for_service(timeout_sec=30.0):
            req = LoadPart.Request(part_id=order.part_id, robot_id=self._robot)
            res = self._wait_future(self._load.call_async(req), 60.0)
        if res is None or not res.success:
            bb['failure_code'] = 'load_failed'
            return Status.FAILURE
        return Status.SUCCESS

    def _act_log_fault(self, bb: Dict) -> Status:
        self.get_logger().warn(
            f"recovery grasp={bb.get('grasp_attempts')} dock={bb.get('dock_attempts')} "
            f"code={bb.get('failure_code')}"
        )
        return Status.SUCCESS

    def _act_redock(self, bb: Dict) -> Status:
        # Recovery helper: try a dock, then AlwaysFailure forces Retry.
        self._call_action(self._dock, self._dock_goal())
        return Status.SUCCESS

    def _act_report(self, bb: Dict) -> Status:
        bb['success'] = True
        bb['failure_code'] = ''
        return Status.SUCCESS

    def _act_acquire(self, bb: Dict) -> Status:
        # The other robot may need its whole recovery budget first.
        deadline = time.monotonic() + 1800.0
        while rclpy.ok() and time.monotonic() < deadline:
            if not self._mutex.wait_for_service(timeout_sec=0.5):
                time.sleep(0.2)
                continue
            req = SetStationBusy.Request()
            req.busy = True
            req.robot_id = self._robot
            fut = self._mutex.call_async(req)
            res = self._wait_future(fut, 2.0)
            if res is not None and res.granted:
                bb['holds_station'] = True
                return Status.SUCCESS
            time.sleep(0.4)
        self._act_release(bb)  # also leaves the waiting line
        bb['failure_code'] = 'station_busy'
        return Status.FAILURE

    def _act_release(self, bb: Dict) -> Status:
        bb['holds_station'] = False
        req = SetStationBusy.Request()
        req.busy = False
        req.robot_id = self._robot
        if self._mutex.wait_for_service(timeout_sec=1.0):
            fut = self._mutex.call_async(req)
            self._wait_future(fut, 2.0)
        return Status.SUCCESS

    def _publish_result(self, bb: Dict) -> None:
        order: Order = bb['order']
        msg = OrderResult()
        msg.order_id = order.order_id
        msg.part_id = order.part_id
        msg.shelf_slot = order.shelf_slot
        msg.assigned_robot_id = self._robot
        msg.success = bool(bb.get('success'))
        msg.failure_code = str(bb.get('failure_code', ''))
        msg.placement_error = float(bb.get('placement_error', 0.0))
        msg.dock_error = float(bb.get('dock_error', 0.0))
        msg.grasp_attempts = int(bb.get('grasp_attempts', 0))
        msg.dock_attempts = int(bb.get('dock_attempts', 0))
        start = bb.get('start')
        now = self.get_clock().now()
        msg.end = now.to_msg()
        if start is not None:
            msg.start = start.to_msg()
            msg.cycle_time = (now - start).nanoseconds / 1e9
        self._results.publish(msg)
        self.get_logger().info(
            f"order {order.order_id} success={msg.success} "
            f"grasp={msg.grasp_attempts} dock={msg.dock_attempts}"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BtExecutor()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
