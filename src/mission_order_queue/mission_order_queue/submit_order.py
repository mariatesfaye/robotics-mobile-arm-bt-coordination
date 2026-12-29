import argparse
import sys
import time
import uuid

import rclpy
from rclpy.node import Node

from mission_interfaces.msg import Order, OrderResult
from mission_interfaces.srv import SubmitOrder


def main(args=None) -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--part', default='box')
    parser.add_argument('--slot', default='slot_1')
    parser.add_argument('--id', default='')
    parser.add_argument('--robot', default='')
    parser.add_argument('--wait', action='store_true', help='wait for the result; exit 0 only if delivered')
    parser.add_argument('--timeout', type=float, default=900.0, help='seconds to wait')
    parsed, rest = parser.parse_known_args(args=args)
    rclpy.init(args=rest)
    node = Node('submit_order_cli')
    if parsed.wait and not parsed.id:
        parsed.id = f'cli-{uuid.uuid4().hex[:6]}'
    results = {}
    node.create_subscription(
        OrderResult, '/mission/order_result', lambda m: results.update({m.order_id: m}), 10
    )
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
    print(future.result().message, flush=True)
    code = 0
    if parsed.wait:
        end = time.monotonic() + parsed.timeout
        while parsed.id not in results and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.5)
        res = results.get(parsed.id)
        if res is None:
            print(f'{parsed.id}: no result within {parsed.timeout:.0f} s')
            code = 3
        else:
            print(
                f'{parsed.id}: success={res.success} code={res.failure_code or "-"} '
                f'cycle={res.cycle_time:.0f} s placement_error={res.placement_error * 1000:.0f} mm '
                f'grasp_attempts={res.grasp_attempts} dock_attempts={res.dock_attempts}'
            )
            code = 0 if res.success else 4
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)
