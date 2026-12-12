import numpy as np

from part_perception.pca_pose import depth_to_points, fit_pca_pose


def test_pca_on_box_cluster():
    rng = np.random.default_rng(0)
    pts = rng.uniform([-0.04, -0.03, -0.025], [0.04, 0.03, 0.025], size=(200, 3))
    pts += np.array([0.5, 0.1, 0.8])
    fitted = fit_pca_pose(pts)
    assert fitted is not None
    xyz, rot, conf = fitted
    assert np.allclose(xyz, [0.5, 0.1, 0.8], atol=0.02)
    assert abs(np.linalg.det(rot) - 1.0) < 0.05
    assert conf > 0.1


def test_unseen_l_bracket_uses_same_pca():
    """l_bracket is two boxes; pipeline is still generic PCA, no extra model."""
    rng = np.random.default_rng(1)
    a = rng.uniform([-0.05, -0.02, -0.02], [0.05, 0.02, 0.02], size=(120, 3))
    b = rng.uniform([-0.02, 0.0, -0.02], [0.02, 0.12, 0.02], size=(120, 3))
    fitted = fit_pca_pose(np.vstack([a, b]))
    assert fitted is not None


def test_depth_to_points_filters():
    depth = np.full((8, 8), 1.0)
    depth[0, 0] = 0.01
    depth[1, 1] = 9.0
    pts = depth_to_points(depth, fx=100, fy=100, cx=4, cy=4, stride=1)
    assert len(pts) < 64
    assert (pts[:, 2] > 0.2).all()
