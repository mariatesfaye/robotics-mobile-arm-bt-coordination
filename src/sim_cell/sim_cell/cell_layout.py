"""Single source of truth for the 8 m cell.

Coordinates are in the `world` / `map` frame. Yaw is radians about +z.
"""

from math import pi

WORLD_NAME = 'cell'

# Occupancy map
MAP_RESOLUTION = 0.05
MAP_SIZE_M = 8.0
MAP_ORIGIN_XY = (-4.0, -4.0)

NAMED_POSES = {
    'part_bin_A': {'x': -2.00, 'y': 1.35, 'yaw': pi / 2.0},
    'approach_dock': {'x': 0.70, 'y': 0.00, 'yaw': 0.0},
    'dock_pose': {'x': 1.55, 'y': 0.00, 'yaw': 0.0},
    'staging': {'x': -2.00, 'y': -2.00, 'yaw': 0.0},
}

SPAWN = {
    'mobile': {'x': -3.0, 'y': 0.0, 'yaw': 0.0},
    'mobile2': {'x': -3.0, 'y': -1.2, 'yaw': 0.0},
    'station': {'x': 2.50, 'y': 0.0, 'yaw': 0.0},
}

DOCK_FRAME = {'x': 1.55, 'y': 0.0, 'z': 0.0, 'yaw': 0.0}

# Pedestal top is station_base. Camera looks at the dock presentation volume.
STATION_BASE = {'x': 2.50, 'y': 0.0, 'z': 0.80}
CAMERA = {
    'x': 2.50,
    'y': 0.55,
    'z': 1.25,
    'r': 0.0,
    'p': 0.70,
    'yaw': -pi / 2.0,
}

SHELF_SLOTS = {
    'slot_1': {'x': 3.35, 'y': -0.25, 'z': 0.90, 'yaw': pi},
    'slot_2': {'x': 3.35, 'y': 0.00, 'z': 0.90, 'yaw': pi},
    'slot_3': {'x': 3.35, 'y': 0.25, 'z': 0.90, 'yaw': pi},
}

BIN = {'x': -2.0, 'y': 2.15, 'z': 0.20}

PART_SPAWNS = {
    'box': {'x': -2.00, 'y': 2.00, 'z': 0.28, 'yaw': 0.15},
    'cylinder': {'x': -1.75, 'y': 2.00, 'z': 0.28, 'yaw': 0.0},
    'l_bracket': {'x': -2.25, 'y': 2.00, 'z': 0.28, 'yaw': 0.4},
}

# Occupied rectangles (xmin, xmax, ymin, ymax) for the static map, world frame.
OCCUPIED = [
    (2.20, 2.80, -0.25, 0.25),   # pedestal
    (3.15, 3.55, -0.45, 0.45),   # shelf
    (-2.45, -1.55, 1.85, 2.45),  # bin
    (-4.00, -3.85, -4.00, 4.00),  # walls
    (3.85, 4.00, -4.00, 4.00),
    (-4.00, 4.00, -4.00, -3.85),
    (-4.00, 4.00, 3.85, 4.00),
]

TUNING_PARTS = ('box', 'cylinder')
UNSEEN_PART = 'l_bracket'

DOCK_TOLERANCE_M = 0.12
CALIBRATION_POS_TOL_M = 0.01
CALIBRATION_YAW_TOL_RAD = 0.035  # ~2 deg
