import math

from arm_bringup.geometry import compose, held_envelope, inverse, place_tcp


def _close(a, b):
    assert all(math.isclose(x, y, abs_tol=1e-9) for x, y in zip(a, b)), (a, b)


def test_inverse():
    p = (0.4, -0.2, 0.7)
    _close(compose(p, inverse(p)), (0.0, 0.0, 0.0))


def test_part_lands_on_slot_even_if_grasped_off_centre():
    part, grasp, slot = (1.9, 0.1, 0.3), (1.93, 0.08, 0.5), (3.12, 0.25, math.pi)
    tcp = place_tcp(part, grasp, slot)
    part_in_tcp = compose(inverse(grasp), part)
    _close(compose(tcp, part_in_tcp), slot)


def test_envelope_reaches_below_the_part():
    # Tool z points down, so the lowest point is centre + height / 2.
    height, centre = held_envelope(below=0.012, margin=0.015)
    assert math.isclose(centre + height / 2.0, 0.027)
    height, centre = held_envelope(below=0.012, margin=0.0)
    assert math.isclose(centre + height / 2.0, 0.012)
