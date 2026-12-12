"""Submit paired trials against a live system and log CSV.

Does not import mission_bt. Arms faults only through /mission/inject_fault.
"""

from __future__ import annotations

import math
import os
import time
from datetime import datetime, timezone

import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

from evaluation_runner.protocol import (
    FLAKE_FIELDS,
    TRIAL_FIELDS,
    WATCHDOG_SEC,
    actual_frame,
    append_csv,
    is_flake,
    load_completed,
    matrix,
)
from mission_interfaces.msg import Order, OrderResult
from mission_interfaces.srv import InjectFault, SubmitOrder


class ProtocolRunner(Node):
    def __init__(self) -> None:
        super().__init__('protocol_runner')
        self.declare_parameter('condition', 'nominal')
        self.declare_parameter('mode', 'baseline')
        self.declare_parameter('results_dir', 'eval_results')
        self.declare_parameter('watchdog_sec', WATCHDOG_SEC)
        self.declare_parameter('batch_start', 0)
        self.declare_parameter('batch_count', 30)
        self._condition = self.get_parameter('condition').value
        self._mode = self.get_parameter('mode').value
        self._dir = self.get_parameter('results_dir').value
        os.makedirs(self._dir, exist_ok=True)
        self._submit = self.create_client(SubmitOrder, '/mission/submit_order')
        self._inject = self.create_client(InjectFault, '/mission/inject_fault')
        self._last: OrderResult | None = None
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self.create_subscription(OrderResult, '/mission/order_result', self._on_result, 10)
        self.get_logger().info(f'Protocol {self._condition}/{self._mode}')

    def _on_result(self, msg: OrderResult) -> None:
        self._last = msg

    def _wait_result(self, order_id: str, timeout: float) -> OrderResult | None:
        deadline = time.monotonic() + timeout
        self._last = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self._last is not None and self._last.order_id == order_id:
                return self._last
        return None

    def _placement_from_actual(self, part_id: str, shelf_slot: str):
        """Placement vs shelf using Fortress actual frame, never the estimate TF."""
        frame = actual_frame(part_id)
        slot = shelf_slot if str(shelf_slot).startswith('shelf/') else f'shelf/{shelf_slot}'
        try:
            t = self._tf.lookup_transform(slot, frame, rclpy.time.Time())
        except Exception:
            return None, None
        dx = t.transform.translation.x
        dy = t.transform.translation.y
        dz = t.transform.translation.z
        pe = math.sqrt(dx * dx + dy * dy + dz * dz)
        qz = t.transform.rotation.z
        qw = t.transform.rotation.w
        ye = math.atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz)
        return pe, ye

    def run_batch(self) -> None:
        start = int(self.get_parameter('batch_start').value)
        count = int(self.get_parameter('batch_count').value)
        watchdog = float(self.get_parameter('watchdog_sec').value)
        rows = [
            r
            for r in matrix()
            if r['condition'] == self._condition
            and r['mode'] == self._mode
            and start <= r['trial_index'] < start + count
        ]
        if not self._submit.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('submit_order missing')
            return
        csv_path = os.path.join(self._dir, 'trials.csv')
        done = load_completed(csv_path)
        for spec in rows:
            key = (spec['condition'], spec['mode'], spec['trial_index'])
            if key in done:
                self.get_logger().info(f'skip existing {key}')
                continue
            self._run_one(spec, watchdog)

    def _run_one(self, spec: dict, watchdog: float) -> None:
        order_id = f"{spec['condition']}-{spec['mode']}-{spec['trial_index']}"
        if spec['inject_fault']:
            self._arm_faults()
        req = SubmitOrder.Request()
        req.order = Order(
            order_id=order_id,
            part_id=spec['part_id']
            if spec['part_id'].startswith('part_')
            else f"part_{spec['part_id']}",
            shelf_slot=spec['shelf_slot'],
            assigned_robot_id='mobile',
        )
        t0 = datetime.now(timezone.utc).isoformat()
        fut = self._submit.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        result = self._wait_result(order_id, watchdog)
        t1 = datetime.now(timezone.utc).isoformat()
        timed_out = result is None
        code = 'watchdog' if timed_out else result.failure_code
        flake = is_flake(code, timed_out)
        row = {
            'trial_index': spec['trial_index'],
            'seed': spec['seed'],
            'order_id': order_id,
            'part_id': req.order.part_id,
            'shelf_slot': spec['shelf_slot'],
            'mode': spec['mode'],
            'condition': spec['condition'],
            'start': t0,
            'end': t1,
            'success': False if timed_out else bool(result.success),
            'failure_code': code,
            'placement_error_m': 0.0 if timed_out else result.placement_error,
            'yaw_error_rad': 0.0 if timed_out else result.yaw_error,
            'dock_error_m': 0.0 if timed_out else result.dock_error,
            'grasp_attempts': 0 if timed_out else result.grasp_attempts,
            'dock_attempts': 0 if timed_out else result.dock_attempts,
            'flake': flake,
            'cycle_time': 0.0 if timed_out else result.cycle_time,
        }
        if not timed_out:
            pe, ye = self._placement_from_actual(req.order.part_id, spec['shelf_slot'])
            if pe is not None:
                row['placement_error_m'] = pe
            if ye is not None:
                row['yaw_error_rad'] = ye
        append_csv(os.path.join(self._dir, 'trials.csv'), row, TRIAL_FIELDS)
        if flake:
            append_csv(
                os.path.join(self._dir, 'flakes.csv'),
                {
                    'seed': spec['seed'],
                    'condition': spec['condition'],
                    'mode': spec['mode'],
                    'reason': code,
                    'timestamp': t1,
                },
                FLAKE_FIELDS,
            )
            self.get_logger().warn(f'FLAKE {order_id} {code}')
        else:
            self.get_logger().info(f'logged {order_id} success={row["success"]}')

    def _arm_faults(self) -> None:
        if not self._inject.wait_for_service(timeout_sec=2.0):
            return
        for name, code in (
            ('dock_at_station', 'injected_dock_fail'),
            ('pick_and_place', 'grasp_slip'),
        ):
            req = InjectFault.Request()
            req.action_name = name
            req.fail_count = 1
            req.failure_code = code
            fut = self._inject.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ProtocolRunner()
    node.run_batch()
    node.destroy_node()
    rclpy.shutdown()
