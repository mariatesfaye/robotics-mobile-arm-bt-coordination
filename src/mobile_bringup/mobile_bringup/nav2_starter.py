"""Bring the Nav2 nodes of one robot up: configure all, then activate all.

nav2_lifecycle_manager waits forever for an answer. While many nodes start at once, Humble
can lose the first service reply, and then Nav2 never starts. This node looks at the real
state of every Nav2 node and asks again until the state is reached.
"""

import time

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class Nav2Starter(Node):
    def __init__(self) -> None:
        super().__init__('nav2_starter')
        names = self.declare_parameter('node_names', ['']).value
        self._get = {n: self.create_client(GetState, f'{n}/get_state') for n in names}
        self._change = {n: self.create_client(ChangeState, f'{n}/change_state') for n in names}

    def _call(self, client, request, timeout: float):
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result() if future.done() else None

    def _reach(self, name: str, transition: int, before: int, done: tuple) -> None:
        while rclpy.ok():
            reply = self._call(self._get[name], GetState.Request(), 3.0)
            state = reply.current_state.id if reply else None
            if state in done:
                return
            if state != before:  # still busy, or the answer got lost
                time.sleep(0.2)
                continue
            request = ChangeState.Request(transition=Transition(id=transition))
            reply = self._call(self._change[name], request, 10.0)
            if reply is None:
                self.get_logger().warn(f'{name} did not answer, checking its state')
            elif not reply.success:
                self.get_logger().warn(f'{name} refused the transition, trying again')
                time.sleep(1.0)

    def start(self) -> None:
        for name in self._get:
            self._reach(
                name, Transition.TRANSITION_CONFIGURE,
                State.PRIMARY_STATE_UNCONFIGURED,
                (State.PRIMARY_STATE_INACTIVE, State.PRIMARY_STATE_ACTIVE),
            )
        for name in self._get:
            self._reach(
                name, Transition.TRANSITION_ACTIVATE,
                State.PRIMARY_STATE_INACTIVE, (State.PRIMARY_STATE_ACTIVE,),
            )
        self.get_logger().info('Managed nodes are active')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Nav2Starter()
    try:
        node.start()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()
