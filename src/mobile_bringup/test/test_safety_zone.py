import math

from mobile_bringup.safety_zone import blocked

N = 360
INC = 2 * math.pi / (N - 1)
APPROACH = (1.2, 0.0, 0.0)


def scan(*hits, far=5.0):
    """Lidar ranges with (angle in degrees, range) hits, each three points wide."""
    ranges = [far] * N
    for deg, r in hits:
        i = round((math.radians(deg) + math.pi) / INC)
        for k in (-1, 0, 1):
            ranges[(i + k) % N] = r
    return ranges


def check(ranges, pose=APPROACH, speed=0.2):
    return blocked(ranges, -math.pi, INC, pose, speed)


def test_free_way():
    assert not check(scan())


def test_legs_in_front_stop_forward_motion_only():
    legs = scan((0, 0.40))
    assert check(legs, speed=0.2)
    assert not check(legs, speed=-0.2)
    assert not check(legs, speed=0.0)


def test_person_behind_stops_reversing_only():
    legs = scan((179, 0.45))
    assert check(legs, speed=-0.2)
    assert not check(legs, speed=0.2)


def test_something_beside_the_robot_is_ignored():
    assert not check(scan((90, 0.5)))


def test_pedestal_does_not_stop_docking():
    # Pedestal face at x = 2.40, robot nearly docked at 1.93.
    assert not check(scan((0, 0.37)), pose=(1.93, 0.0, 0.0))


def test_single_noisy_point_is_ignored():
    ranges = scan()
    ranges[N // 2] = 0.4
    assert not check(ranges)
