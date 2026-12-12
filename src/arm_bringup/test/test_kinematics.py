import math

import numpy as np

from arm_bringup.ur5e_kinematics import HOME, READY, fk, ik, pose_xyzrpy


def test_fk_home_reaches_forward():
    t = fk(HOME)
    assert t.shape == (4, 4)
    assert np.isfinite(t).all()
    # Wrist is above the base, not at the origin.
    assert t[2, 3] > 0.1


def test_ik_roundtrip_near_ready():
    seed = READY.copy()
    target = fk(seed)
    target[0, 3] += 0.02
    target[2, 3] += 0.01
    q = ik(target, seed=seed)
    assert q is not None
    got = fk(q)
    err = np.linalg.norm(got[:3, 3] - target[:3, 3])
    assert err < 0.01


def test_downward_grasp_pose():
    t = pose_xyzrpy(0.3, 0.0, 0.2, pitch=math.pi)
    assert t[2, 2] < 0  # z axis of tool points down-ish
