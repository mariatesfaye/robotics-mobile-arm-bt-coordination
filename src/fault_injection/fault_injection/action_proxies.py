"""Pass-through action servers on the public names.

The BT calls /mobile/dock_at_station and /arm/pick_and_place. This node
advertises those names and forwards to *_internal* unless a fault is armed.
"""

from __future__ import annotations

from threading import Event, Lock
from typing import Dict, Tuple

import rclpy
from rclpy.action import ActionClient, ActionServer, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from mission_interfaces.action import DockAtStation, PickAndPlace
from mission_interfaces.srv import InjectFault


class ActionProxies(Node):
    def __init__(self) -> None:
        super().__init__('action_proxies')
        self.declare_parameter('mobile_namespace', 'mobile')
        self.declare_parameter('proxy_arm', True)
        self._lock = Lock()
        # action_name -> (remaining fails, failure_code)
        self._armed: Dict[str, Tuple[int, str]] = {}
        self._group = ReentrantCallbackGroup()
        ns = self.get_parameter('mobile_namespace').value
        self._dock_client = ActionClient(
            self, DockAtStation, f'/{ns}/_internal/dock_at_station', callback_group=self._group
        )
        self._pp_client = ActionClient(
            self, PickAndPlace, '/arm/_internal/pick_and_place', callback_group=self._group
        )
        self.create_service(InjectFault, '/mission/inject_fault', self._inject)
        ActionServer(
            self,
            DockAtStation,
            f'/{ns}/dock_at_station',
            execute_callback=self._exec_dock,
            goal_callback=lambda _g: GoalResponse.ACCEPT,
            callback_group=self._group,
        )
        if self.get_parameter('proxy_arm').value:
            ActionServer(
                self,
                PickAndPlace,
                '/arm/pick_and_place',
                execute_callback=self._exec_pp,
                goal_callback=lambda _g: GoalResponse.ACCEPT,
                callback_group=self._group,
            )
        self.get_logger().info('Fault-injection proxies up (pass-through until armed)')

    def _inject(self, req: InjectFault.Request, res: InjectFault.Response):
        with self._lock:
            self._armed[req.action_name] = (int(req.fail_count), req.failure_code)
        res.armed = True
        res.message = f'{req.action_name} x{req.fail_count} -> {req.failure_code}'
        self.get_logger().warn(res.message)
        return res

    def _consume(self, name: str) -> Tuple[bool, str]:
        with self._lock:
            left, code = self._armed.get(name, (0, ''))
            if left <= 0:
                return False, ''
            self._armed[name] = (left - 1, code)
            return True, code

    def _exec_dock(self, goal_handle):
        fail, code = self._consume('dock_at_station')
        result = DockAtStation.Result()
        if fail:
            result.success = False
            result.failure_code = code or 'injected_dock_fail'
            result.dock_error = 1.0
            goal_handle.abort()
            return result
        wrapped = self._forward(self._dock_client, goal_handle.request)
        if wrapped is None:
            result.success = False
            result.failure_code = 'internal_reject'
            goal_handle.abort()
            return result
        result = wrapped.result
        if result.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def _wait(self, future, timeout: float = 900.0):
        """Wall-clock guard against a dead server only. The internal servers have their own
        limits. A short limit here gave up on a working arm when the simulation ran slowly.
        """
        event = Event()
        future.add_done_callback(lambda _f: event.set())
        if not event.wait(timeout):
            return None
        return future.result()

    def _forward(self, client, request):
        client.wait_for_server()
        send = client.send_goal_async(request)
        gh = self._wait(send)
        if gh is None or not gh.accepted:
            return None
        return self._wait(gh.get_result_async())

    def _exec_pp(self, goal_handle):
        fail, code = self._consume('pick_and_place')
        result = PickAndPlace.Result()
        if fail:
            result.success = False
            result.failure_code = code or 'grasp_slip'
            goal_handle.abort()
            return result
        wrapped = self._forward(self._pp_client, goal_handle.request)
        if wrapped is None:
            result.success = False
            result.failure_code = 'internal_reject'
            goal_handle.abort()
            return result
        result = wrapped.result
        if result.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ActionProxies()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
