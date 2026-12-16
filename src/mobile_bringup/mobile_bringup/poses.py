"""Named poses. Mirrors sim_cell.cell_layout so mobile_bringup does not
import the simulation package.
"""

from math import pi

NAMED_POSES = {
    'part_bin_A': {'x': -2.00, 'y': 1.35, 'yaw': pi / 2.0},
    'approach_dock': {'x': 1.75, 'y': 0.00, 'yaw': 0.0},
    'dock_pose': {'x': 2.05, 'y': 0.00, 'yaw': 0.0},
    'staging': {'x': -2.00, 'y': -2.00, 'yaw': 0.0},
}

DOCK_TOLERANCE_M = 0.12


def pose_in_odom(pose: dict, origin_x: float, origin_y: float) -> dict:
    """Wheel odom is zero at spawn; named poses are in the static world frame."""
    return {
        'x': pose['x'] - origin_x,
        'y': pose['y'] - origin_y,
        'yaw': pose['yaw'],
    }
