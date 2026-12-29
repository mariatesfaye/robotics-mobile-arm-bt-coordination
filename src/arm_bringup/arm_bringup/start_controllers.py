"""Load and activate the arm's controllers, then exit with code 0.

Replaces the controller_manager spawner. While the system starts, a reply can get lost.
The spawner then asks again, is told that the controller is already active, and gives up.
This program looks at the actual state each time and does only what is still missing.
"""

import sys
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from controller_manager_msgs.srv import (
    ConfigureController,
    ListControllers,
    LoadController,
    SwitchController,
)

CONTROLLERS = ['joint_state_broadcaster', 'joint_trajectory_controller', 'gripper_controller']
TIMEOUT_SEC = 90.0  # real time


def next_step(states: Dict[str, str], wanted: List[str]) -> Optional[Tuple[str, str]]:
    """(service, controller) that brings the first unfinished controller forward."""
    for name in wanted:
        state = states.get(name)
        if state is None:
            return 'load_controller', name
        if state == 'unconfigured':
            return 'configure_controller', name
        if state != 'active':
            return 'switch_controller', name
    return None


def main(args=None) -> None:
    rclpy.init(args=args)
    node = rclpy.create_node('start_controllers')
    kinds = {
        'list_controllers': ListControllers,
        'load_controller': LoadController,
        'configure_controller': ConfigureController,
        'switch_controller': SwitchController,
    }
    clients = {
        name: node.create_client(kind, f'controller_manager/{name}') for name, kind in kinds.items()
    }
    end = time.monotonic() + TIMEOUT_SEC

    def call(service, **fields):
        client = clients[service]
        if not client.wait_for_service(timeout_sec=2.0):
            return None
        future = client.call_async(kinds[service].Request(**fields))
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        return future.result() if future.done() else None

    done = False
    while time.monotonic() < end:
        listed = call('list_controllers')
        if listed is None:
            continue
        step = next_step({c.name: c.state for c in listed.controller}, CONTROLLERS)
        if step is None:
            done = True
            break
        service, name = step
        if service == 'switch_controller':
            res = call(
                service,
                activate_controllers=[name],
                strictness=SwitchController.Request.STRICT,
                activate_asap=True,
            )
        else:
            res = call(service, name=name)
        if res is None or not res.ok:
            node.get_logger().warn(f'{service} {name}: no confirmation, checking the state')
            time.sleep(0.5)
    if done:
        node.get_logger().info('all arm controllers are active')
    else:
        node.get_logger().error('the arm controllers did not become active')
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if done else 1)
