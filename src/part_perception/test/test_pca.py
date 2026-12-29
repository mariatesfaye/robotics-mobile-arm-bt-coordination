import math

import numpy as np
import pytest

from part_perception.pca_pose import depth_to_points, find_grasp, fit_pca_pose, segment_part

TRAY = 0.30
XR, YR = (1.55, 2.35), (-0.4, 0.4)


def _solid(boxes, x, y, yaw, height, n=6000, seed=0):
    """Surface-like samples of a flat part made of boxes (cx, cy, sx, sy)."""
    rng = np.random.default_rng(seed)
    pts = np.vstack(
        [rng.uniform([cx - sx / 2, cy - sy / 2], [cx + sx / 2, cy + sy / 2], (n, 2)) for cx, cy, sx, sy in boxes]
    )
    c, s = math.cos(yaw), math.sin(yaw)
    out = pts @ np.array([[c, s], [-s, c]]) + [x, y]
    return np.column_stack([out, rng.uniform(TRAY, TRAY + height, len(out))])


BOX = [(0, 0, 0.08, 0.06)]
BRACKET = [(0.03, 0, 0.10, 0.04), (-0.03, 0.04, 0.04, 0.12)]


def _scene(part):
    rng = np.random.default_rng(9)
    tray = np.column_stack([rng.uniform(1.8, 2.1, 5000), rng.uniform(-0.15, 0.15, 5000), np.full(5000, TRAY)])
    return np.vstack([tray, part])


@pytest.mark.parametrize('yaw', [-0.6, 0.0, 0.3, 1.2])
def test_box_pose_ignores_the_tray(yaw):
    seg = segment_part(_scene(_solid(BOX, 1.97, 0.05, yaw, 0.05)), TRAY, XR, YR)
    xyz, rot, _ = fit_pca_pose(seg)
    assert np.allclose(xyz[:2], [1.97, 0.05], atol=0.003)
    err = math.atan2(rot[1, 0], rot[0, 0]) - yaw
    assert abs((err + math.pi / 2) % math.pi - math.pi / 2) < 0.12


def test_box_grasp_closes_on_the_short_side():
    seg = segment_part(_scene(_solid(BOX, 1.97, 0.05, 0.3, 0.05)), TRAY, XR, YR)
    xyz, rot, _ = fit_pca_pose(seg)
    x, y, yaw, width = find_grasp(seg, xyz, math.atan2(rot[1, 0], rot[0, 0]))
    assert width < 0.072
    assert math.hypot(x - 1.97, y - 0.05) < 0.01
    assert abs((yaw - 0.3 + math.pi / 2) % math.pi - math.pi / 2) < 0.15


def test_unseen_l_bracket_gets_a_real_grasp():
    """Same generic pipeline: the fingers must land on one leg, not across the L."""
    seg = segment_part(_scene(_solid(BRACKET, 1.95, 0.0, 0.0, 0.04)), TRAY, XR, YR)
    xyz, rot, _ = fit_pca_pose(seg)
    grasp = find_grasp(seg, xyz, math.atan2(rot[1, 0], rot[0, 0]))
    assert grasp is not None
    assert grasp[3] < 0.055


def test_empty_tray_is_not_a_part():
    assert segment_part(_scene(np.empty((0, 3))), TRAY, XR, YR) is None


def test_depth_to_points_filters_infinite_and_far():
    depth = np.full((8, 8), 1.0)
    depth[0, 0], depth[1, 1], depth[2, 2] = 0.01, 9.0, np.inf
    pts = depth_to_points(depth, fx=100, fy=100, cx=4, cy=4)
    assert len(pts) == 61
    assert np.allclose(pts[:, 2], 1.0)
