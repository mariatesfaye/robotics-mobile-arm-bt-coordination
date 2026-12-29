"""Named poses in the map frame. Mirrors sim_cell.cell_layout so mobile_bringup does
not import the simulation package (sim_cell/test/test_layout.py keeps them equal).
"""

from math import pi

NAMED_POSES = {
    'part_bin_A': {'x': -2.00, 'y': 1.35, 'yaw': pi / 2.0},
    'part_bin_B': {'x': -0.40, 'y': 1.35, 'yaw': pi / 2.0},
    'approach_dock': {'x': 1.20, 'y': 0.00, 'yaw': 0.0},
    'dock_pose': {'x': 1.95, 'y': 0.00, 'yaw': 0.0},
    'staging': {'x': -2.00, 'y': -2.00, 'yaw': 0.0},
    'staging_mobile2': {'x': -0.40, 'y': -2.00, 'yaw': 0.0},
}

# The second robot has its own bin and parking spot, so only the station is shared.
PER_ROBOT = {
    'mobile2': {'part_bin_A': 'part_bin_B', 'staging': 'staging_mobile2'},
}

DOCK_TOLERANCE_M = 0.08


def resolve(name: str, robot: str) -> dict:
    """Pose for a mission-level name. Raises KeyError for an unknown name."""
    return NAMED_POSES[PER_ROBOT.get(robot, {}).get(name, name)]
