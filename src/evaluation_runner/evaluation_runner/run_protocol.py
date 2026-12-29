"""Submit paired trials against a live system and log CSV.

Does not import mission_bt. Arms faults only through /mission/inject_fault.
Before each trial it puts all parts back in the bins and applies that trial's dock
offset and part placement. It refuses to run if the stack is in the other mode, or if
obstacles are missing or in the way of a condition without them.
Exit code 3 means an infrastructure flake: restart the stack and run again.
"""

from __future__ import annotations

import math
import os
import sys
import time
from datetime import datetime, timezone

import rclpy
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float32
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from evaluation_runner.protocol import (
    FLAKE_FIELDS,
    OBSTACLES,
    TRIAL_FIELDS,
    WATCHDOG_SEC,
    actual_frame,
    append_csv,
    delivered,
    is_flake,
    load_for,
    load_completed,
    matrix,
    yaw_error,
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
        self._reset = self.create_client(Trigger, '/sim/reset_parts')
        self._last: OrderResult | None = None
        self._person_min: float | None = None
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, self)
        self.create_subscription(OrderResult, '/mission/order_result', self._on_result, 10)
        self.create_subscription(Float32, '/sim/person_min_distance', self._on_person, 10)
        self.get_logger().info(f'Protocol {self._condition}/{self._mode}')

    def _on_result(self, msg: OrderResult) -> None:
        self._last = msg

    def _on_person(self, msg: Float32) -> None:
        self._person_min = float(msg.data)

    def _wait_result(self, order_id: str, timeout: float) -> OrderResult | None:
        """Wait up to `timeout` seconds of simulation time (and at most 40 wall minutes)."""
        clock = self.get_clock()
        end = clock.now() + rclpy.duration.Duration(seconds=timeout)
        wall_end = time.monotonic() + 2400.0
        while clock.now() < end and time.monotonic() < wall_end:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self._last is not None and self._last.order_id == order_id:
                return self._last
        return None

    def _call(self, client, request, timeout: float = 60.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'{client.srv_name} is not available')
        # A reply can get lost right after a client is created. Every request sent through
        # here sets a state, so asking again is safe.
        for _ in range(4):
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=timeout / 4)
            if future.done() and future.result() is not None:
                return future.result()
            self.get_logger().warn(f'{client.srv_name} did not answer, asking again')
        raise RuntimeError(f'{client.srv_name} did not answer')

    def _set(self, node: str, values: dict) -> None:
        client = self.create_client(SetParameters, f'{node}/set_parameters')
        req = SetParameters.Request(
            parameters=[Parameter(k, value=float(v)).to_parameter_msg() for k, v in values.items()]
        )
        results = self._call(client, req).results
        self.destroy_client(client)
        if not all(r.successful for r in results):
            raise RuntimeError(f'could not set {values} on {node}')

    def _stack_mode(self) -> str:
        client = self.create_client(GetParameters, '/oracle_tf_publisher/get_parameters')
        res = self._call(client, GetParameters.Request(names=['use_ground_truth']))
        return 'baseline' if res.values[0].bool_value else 'system'

    def _prepare(self, spec: dict) -> None:
        self._set(
            '/mission/bt_executor_mobile',
            {
                'dock_offset_x': spec['offset_x'],
                'dock_offset_y': spec['offset_y'],
                'dock_offset_yaw': spec['offset_yaw'],
            },
        )
        dx, dy, dyaw = load_for(spec['trial_index'])
        self._set('/part_attacher', {'load_dx': dx, 'load_dy': dy, 'load_dyaw': dyaw})
        if not self._call(self._reset, Trigger.Request()).success:
            raise RuntimeError('could not reset the parts')
        if spec['inject_fault']:
            self._arm_faults()

    def _placement_from_actual(self, part_id: str, shelf_slot: str):
        """Planar error, height above the board and yaw, from the Fortress actual frame."""
        for _ in range(10):  # take the settled pose, not one from before the release
            rclpy.spin_once(self, timeout_sec=0.1)
        frame = actual_frame(part_id)
        slot = shelf_slot if str(shelf_slot).startswith('shelf/') else f'shelf/{shelf_slot}'
        try:
            t = self._tf.lookup_transform(slot, frame, rclpy.time.Time())
        except Exception:
            return None, None, None
        dx = t.transform.translation.x
        dy = t.transform.translation.y
        pe = math.hypot(dx, dy)
        qz = t.transform.rotation.z
        qw = t.transform.rotation.w
        ye = yaw_error(part_id, math.atan2(2.0 * qw * qz, 1.0 - 2.0 * qz * qz))
        return pe, t.transform.translation.z, ye

    def run_batch(self) -> int:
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
        if not self._submit.wait_for_service(timeout_sec=180.0):
            self.get_logger().error('submit_order missing')
            return 3
        # Until the first /clock message the time is 0, and a deadline set now would expire at once.
        while rclpy.ok() and self.get_clock().now().nanoseconds == 0:
            rclpy.spin_once(self, timeout_sec=0.1)
        mode = self._stack_mode()
        if mode != self._mode:
            self.get_logger().error(
                f'the running stack is in {mode} mode, not {self._mode}; relaunch it with '
                f'use_ground_truth:={"true" if self._mode == "baseline" else "false"}'
            )
            return 2
        wanted = self._condition == OBSTACLES
        end = time.monotonic() + 10.0  # a new node learns about the others within seconds
        while not self.count_publishers('/sim/person_min_distance') and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        if bool(self.count_publishers('/sim/person_min_distance')) != wanted:
            self.get_logger().error(
                f'{self._condition} needs a stack with obstacles:={str(wanted).lower()}'
            )
            return 2
        csv_path = os.path.join(self._dir, 'trials.csv')
        done = load_completed(csv_path)
        for spec in rows:
            key = (spec['condition'], spec['mode'], spec['trial_index'])
            if key in done:
                self.get_logger().info(f'skip existing {key}')
                continue
            if self._run_one(spec, watchdog):
                return 3
        return 0

    def _run_one(self, spec: dict, watchdog: float) -> bool:
        order_id = f"{spec['condition']}-{spec['mode']}-{spec['trial_index']}"
        self._prepare(spec)
        self._last = None
        self._person_min = None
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
            pe, height, ye = self._placement_from_actual(req.order.part_id, spec['shelf_slot'])
            # Without a true pose the trial cannot be scored.
            row['placement_error_m'] = '' if pe is None else pe
            row['yaw_error_rad'] = '' if ye is None else ye
            row['person_min_m'] = '' if self._person_min is None else self._person_min
            row['success'] = delivered(result.success, pe, height)
            if result.success and not row['success']:
                row['failure_code'] = 'misplaced'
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
            self.get_logger().info(
                f'logged {order_id} success={row["success"]} code={row["failure_code"]} '
                f'error={row["placement_error_m"]} cycle={row["cycle_time"]:.0f}s'
            )
        return flake

    def _arm_faults(self) -> None:
        for name, code in (
            ('dock_at_station', 'injected_dock_fail'),
            ('pick_and_place', 'grasp_slip'),
        ):
            req = InjectFault.Request()
            req.action_name = name
            req.fail_count = 1
            req.failure_code = code
            if not self._call(self._inject, req).armed:
                raise RuntimeError(f'could not arm {name}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ProtocolRunner()
    try:
        code = node.run_batch()
    except (RuntimeError, KeyboardInterrupt) as exc:
        node.get_logger().error(f'stopped: {exc}')
        code = 3
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(code)
