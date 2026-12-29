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
    'part_bin_B': {'x': -0.40, 'y': 1.35, 'yaw': pi / 2.0},
    'approach_dock': {'x': 1.20, 'y': 0.00, 'yaw': 0.0},
    'dock_pose': {'x': 1.95, 'y': 0.00, 'yaw': 0.0},
    'staging': {'x': -2.00, 'y': -2.00, 'yaw': 0.0},
    'staging_mobile2': {'x': -0.40, 'y': -2.00, 'yaw': 0.0},
}

SPAWN = {
    'mobile': {'x': -3.0, 'y': 0.0, 'yaw': 0.0},
    'mobile2': {'x': -3.0, 'y': -1.2, 'yaw': 0.0},
    'station': {'x': 2.50, 'y': 0.0, 'yaw': 0.0},
}

DOCK_FRAME = {'x': 1.95, 'y': 0.0, 'z': 0.0, 'yaw': 0.0}

# Top surface of the mobile robot's carrying tray above the floor.
TRAY_Z = 0.30

# Pedestal top is station_base. The camera hangs on a post beside the dock and
# looks at the tray of a docked robot. Must match ur5e_station.urdf.xacro.
STATION_BASE = {'x': 2.50, 'y': 0.0, 'z': 0.55}
CAMERA = {
    'x': 1.95,
    'y': 0.72,
    'z': 1.45,
    'r': 0.0,
    'p': 1.0122,
    'yaw': -pi / 2.0,
}

# Slot origins lie on the top surface of the shelf board.
SHELF_SLOTS = {
    'slot_1': {'x': 3.12, 'y': -0.25, 'z': 0.60, 'yaw': pi},
    'slot_2': {'x': 3.12, 'y': 0.00, 'z': 0.60, 'yaw': pi},
    'slot_3': {'x': 3.12, 'y': 0.25, 'z': 0.60, 'yaw': pi},
}

BIN = {'x': -2.0, 'y': 2.15, 'z': 0.20}

# z is the resting height of the part centre on the bin floor (0.10) plus 1 cm.
PART_SPAWNS = {
    'box': {'x': -2.00, 'y': 2.15, 'z': 0.135, 'yaw': 0.15},
    'cylinder': {'x': -1.80, 'y': 2.15, 'z': 0.145, 'yaw': 0.0},
    'l_bracket': {'x': -2.22, 'y': 2.12, 'z': 0.13, 'yaw': 0.4},
}
PART_HALF_HEIGHT = {'box': 0.025, 'cylinder': 0.035, 'l_bracket': 0.020}

# Occupied rectangles (xmin, xmax, ymin, ymax), world frame. Used by the tests
# to check the slam_toolbox map in maps/ against the simulated cell.
OCCUPIED = [
    (2.40, 2.60, -0.10, 0.10),   # pedestal
    (1.92, 1.98, 0.80, 0.86),    # camera post
    (3.26, 3.34, -0.40, 0.40),   # shelf upright
    (-2.40, -1.60, 1.91, 2.39),  # bin A
    (-0.80, 0.00, 1.91, 2.39),   # bin B
    (-4.00, -3.90, -4.00, 4.00),  # walls
    (3.90, 4.00, -4.00, 4.00),
    (-4.00, 4.00, -4.00, -3.90),
    (-4.00, 4.00, 3.90, 4.00),
]

TUNING_PARTS = ('box', 'cylinder')
UNSEEN_PART = 'l_bracket'

DOCK_TOLERANCE_M = 0.08
CALIBRATION_POS_TOL_M = 0.01
CALIBRATION_YAW_TOL_RAD = 0.035  # ~2 deg

# A delivered part must rest on the board within this distance of its slot.
PLACEMENT_TOLERANCE_M = 0.05
