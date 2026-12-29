"""Is something in the way of a straight, slow motion? Pure geometry, no ROS.

Nav2 avoids obstacles by itself. Docking and backing out do not use Nav2, so they check
the lidar here and wait until the way is free.
"""

from __future__ import annotations

import math
from typing import Sequence, Tuple

LIDAR_X = 0.10  # lidar position on the robot, see mobile.urdf.xacro
HALF_LENGTH = 0.19
HALF_WIDTH = 0.22  # half of the body plus wheels, and a little room
STOP_DISTANCE = 0.35
# The arm's pedestal, which the robot stops in front of. Anything beyond this x (map
# frame) belongs to the station.
STATION_X = 2.30


def blocked(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    pose: Tuple[float, float, float],
    speed: float,
) -> bool:
    """True if a lidar point lies within STOP_DISTANCE in the direction of speed."""
    if abs(speed) < 1e-3:
        return False
    x0, _, yaw = pose
    hits = 0
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r <= 0.0:
            continue
        a = angle_min + i * angle_increment
        x, y = LIDAR_X + r * math.cos(a), r * math.sin(a)
        ahead = math.copysign(1.0, speed) * x - HALF_LENGTH
        if not 0.0 < ahead < STOP_DISTANCE or abs(y) > HALF_WIDTH:
            continue
        if x0 + math.cos(yaw) * x - math.sin(yaw) * y > STATION_X:
            continue
        hits += 1
    return hits >= 2  # one point alone can be noise
