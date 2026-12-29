from __future__ import annotations

from collections import deque

import rclpy
from rclpy.node import Node

from mission_interfaces.msg import Order
from mission_interfaces.srv import PopOrder, SubmitOrder


class OrderQueue(Node):
    def __init__(self) -> None:
        super().__init__('order_queue')
        self._q: deque[Order] = deque()
        self._count = 0
        self.create_service(SubmitOrder, 'submit_order', self._submit)
        self.create_service(PopOrder, 'pop_order', self._pop)
        self.get_logger().info('Order queue ready')

    def _submit(self, req: SubmitOrder.Request, res: SubmitOrder.Response):
        order = req.order
        self._count += 1
        if not order.order_id:
            order.order_id = f'ord-{self._count}'
        self._q.append(order)
        res.accepted = True
        res.message = f'queued {order.order_id} size={len(self._q)}'
        self.get_logger().info(res.message)
        return res

    def _pop(self, req: PopOrder.Request, res: PopOrder.Response):
        if not self._q:
            res.empty = True
            return res
        robot = req.robot_id
        if robot:
            for i, order in enumerate(self._q):
                if not order.assigned_robot_id or order.assigned_robot_id == robot:
                    res.empty = False
                    res.order = order
                    del self._q[i]
                    return res
            res.empty = True
            return res
        res.empty = False
        res.order = self._q.popleft()
        return res


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OrderQueue()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
