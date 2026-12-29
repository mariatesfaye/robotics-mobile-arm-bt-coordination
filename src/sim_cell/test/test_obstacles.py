import math

from sim_cell.cell_layout import NAMED_POSES, OCCUPIED
from sim_cell.obstacles import (
    CRATE,
    DOCK_SIDE,
    DOCK_SPOT,
    PERSON_RADIUS,
    WALK,
    WALK_SPEED,
    must_yield,
    walk_velocity,
)

ROBOT_RADIUS = 0.25


def test_crate_is_unmapped_but_on_the_way_to_the_dock():
    a, b = NAMED_POSES['part_bin_A'], NAMED_POSES['approach_dock']
    length = math.hypot(b['x'] - a['x'], b['y'] - a['y'])
    off = abs(
        (b['x'] - a['x']) * (CRATE['y'] - a['y']) - (b['y'] - a['y']) * (CRATE['x'] - a['x'])
    ) / length
    assert off < 0.2
    for xmin, xmax, ymin, ymax in OCCUPIED:
        assert not (xmin <= CRATE['x'] <= xmax and ymin <= CRATE['y'] <= ymax)


def test_robot_can_pass_the_crate_on_the_bin_side():
    bin_b_front = min(o[2] for o in OCCUPIED if o[:2] == (-0.80, 0.00))
    gap = bin_b_front - (CRATE['y'] + CRATE['size'][1] / 2)
    assert gap > 2 * ROBOT_RADIUS


def test_the_walk_leaves_every_goal_reachable():
    for name in ('part_bin_A', 'approach_dock', 'staging'):
        p = NAMED_POSES[name]
        assert abs(p['x'] - WALK[0][0]) > PERSON_RADIUS + ROBOT_RADIUS


def test_walk_velocity():
    assert walk_velocity((0, 0), (0, 0.01)) is None
    vx, vy = walk_velocity((0, 0), (0, 2))
    assert (vx, round(vy, 6)) == (0, WALK_SPEED)


def test_person_waits_for_a_robot_in_front_only():
    assert must_yield((0, 0), (0, 0.4), [(0, 0.6)])
    assert not must_yield((0, 0), (0, 0.4), [(0, -0.6)])
    assert not must_yield((0, 0), (0, 0.4), [(0, 1.5)])


def test_person_can_leave_the_dock_while_a_robot_waits_there():
    waiting = (NAMED_POSES['approach_dock']['x'], NAMED_POSES['approach_dock']['y'])
    assert not must_yield(DOCK_SPOT, walk_velocity(DOCK_SPOT, DOCK_SIDE), [waiting])
