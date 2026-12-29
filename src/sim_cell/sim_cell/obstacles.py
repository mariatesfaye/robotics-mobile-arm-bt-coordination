"""Things in the way that are not on the map: a crate and a walking person.

Only used with obstacles:=true. No ROS imports, so the tests run anywhere.
"""

from __future__ import annotations

import math
from typing import Iterable, Optional, Tuple

XY = Tuple[float, float]

# On the straight line from the bin to the dock.
CRATE = {'x': -0.45, 'y': 0.60, 'size': (0.40, 0.40, 0.50)}

# The person walks between these points and crosses the way to the dock and the way back.
WALK: Tuple[XY, XY] = ((0.45, -1.80), (0.45, 1.40))
PERSON_RADIUS = 0.20
WALK_SPEED = 0.4
# A person does not walk into a robot that is right in front of them.
YIELD_DISTANCE = 0.80
# Where the person stands after /sim/block_dock.
DOCK_SPOT: XY = (1.95, 0.0)
# They come and go from the side, because a waiting robot stands in front of the dock.
DOCK_SIDE: XY = (1.95, -1.40)


def walk_velocity(pos: XY, target: XY, speed: float = WALK_SPEED) -> Optional[XY]:
    """Velocity towards target, or None once there."""
    dx, dy = target[0] - pos[0], target[1] - pos[1]
    dist = math.hypot(dx, dy)
    if dist < 0.05:
        return None
    v = min(speed, 2.0 * dist)
    return v * dx / dist, v * dy / dist


def must_yield(pos: XY, velocity: XY, robots: Iterable[XY]) -> bool:
    """True if a robot is close and in the direction of walking."""
    for rx, ry in robots:
        dx, dy = rx - pos[0], ry - pos[1]
        if math.hypot(dx, dy) < YIELD_DISTANCE and dx * velocity[0] + dy * velocity[1] > 0.0:
            return True
    return False
