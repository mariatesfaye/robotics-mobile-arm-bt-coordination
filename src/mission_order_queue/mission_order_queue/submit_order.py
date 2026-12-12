import argparse
import sys

import rclpy
from rclpy.node import Node

from mission_interfaces.msg import Order
from mission_interfaces.srv import SubmitOrder


def main(args=None) -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--part', default='box')
    parser.add_argument('--slot', default='slot_1')
    parser.add_argument('--id', default='')
    parser.add_argument('--robot', default='')
    parsed, rest = parser.parse_known_args(args=args)
    rclpy.init(args=rest)
    node = Node('submit_order_cli')
    client = node.create_client(SubmitOrder, '/mission/submit_order')
    if not client.wait_for_service(timeout_sec=5.0):
        node.get_logger().error('submit_order not available')
        sys.exit(1)
    req = SubmitOrder.Request()
    req.order = Order(
        order_id=parsed.id,
        part_id=parsed.part if parsed.part.startswith('part_') else f'part_{parsed.part}',
        shelf_slot=parsed.slot,
        assigned_robot_id=parsed.robot,
    )
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
    if future.result() is None:
        sys.exit(2)
    print(future.result().message)
    node.destroy_node()
    rclpy.shutdown()
