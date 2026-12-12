"""Named poses. Mirrors sim_cell.cell_layout so mobile_bringup does not
import the simulation package.
"""

from math import pi

NAMED_POSES = {
    'part_bin_A': {'x': -2.00, 'y': 1.35, 'yaw': pi / 2.0},
    'approach_dock': {'x': 0.70, 'y': 0.00, 'yaw': 0.0},
    'dock_pose': {'x': 1.55, 'y': 0.00, 'yaw': 0.0},
    'staging': {'x': -2.00, 'y': -2.00, 'yaw': 0.0},
}

DOCK_TOLERANCE_M = 0.12
