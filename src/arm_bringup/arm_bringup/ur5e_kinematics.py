"""UR5e forward/inverse kinematics.

DH parameters are the Universal Robots published table for UR5e, not a
hand-designed arm. Inverse kinematics is damped least squares around FK.
"""

from __future__ import annotations

import math
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

# a, d, alpha (modified DH / UR convention)
UR5E_DH = [
    (0.0, 0.1625, math.pi / 2.0),
    (-0.425, 0.0, 0.0),
    (-0.3922, 0.0, 0.0),
    (0.0, 0.1333, math.pi / 2.0),
    (0.0, 0.0997, -math.pi / 2.0),
    (0.0, 0.0996, 0.0),
]

JOINT_NAMES = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint',
]

HOME = np.array([0.0, -1.57, 1.57, -1.57, -1.57, 0.0])
READY = np.array([0.0, -1.2, 1.4, -1.7, -1.57, 0.0])


def _dh(a: float, d: float, alpha: float, theta: float) -> np.ndarray:
    ca, sa = math.cos(alpha), math.sin(alpha)
    ct, st = math.cos(theta), math.sin(theta)
    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )


def fk(q: Sequence[float]) -> np.ndarray:
    t = np.eye(4)
    for (a, d, alpha), theta in zip(UR5E_DH, q):
        t = t @ _dh(a, d, alpha, float(theta))
    return t


def _numeric_jacobian(q: np.ndarray, eps: float = 1e-6) -> np.ndarray:
    t0 = fk(q)
    p0 = t0[:3, 3]
    j = np.zeros((6, 6))
    for i in range(6):
        dq = q.copy()
        dq[i] += eps
        ti = fk(dq)
        j[:3, i] = (ti[:3, 3] - p0) / eps
        rerr = ti[:3, :3] @ t0[:3, :3].T
        # vee of skew-symmetric approximation
        j[3, i] = (rerr[2, 1] - rerr[1, 2]) / (2 * eps)
        j[4, i] = (rerr[0, 2] - rerr[2, 0]) / (2 * eps)
        j[5, i] = (rerr[1, 0] - rerr[0, 1]) / (2 * eps)
    return j


def rotation_error(r_current: np.ndarray, r_target: np.ndarray) -> np.ndarray:
    r = r_current.T @ r_target
    return 0.5 * np.array(
        [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]]
    )


def ik(
    target: np.ndarray,
    seed: Optional[Sequence[float]] = None,
    pos_tol: float = 0.004,
    rot_tol: float = 0.04,
    max_iters: int = 80,
    damping: float = 0.08,
) -> Optional[np.ndarray]:
    q = np.array(seed if seed is not None else READY, dtype=float)
    for _ in range(max_iters):
        t = fk(q)
        dp = target[:3, 3] - t[:3, 3]
        dr = rotation_error(t[:3, :3], target[:3, :3])
        err = np.concatenate([dp, dr])
        if np.linalg.norm(dp) < pos_tol and np.linalg.norm(dr) < rot_tol:
            return q
        j = _numeric_jacobian(q)
        jjt = j @ j.T + (damping ** 2) * np.eye(6)
        dq = j.T @ np.linalg.solve(jjt, err)
        q = q + dq
        q = (q + math.pi) % (2 * math.pi) - math.pi
    t = fk(q)
    if np.linalg.norm(target[:3, 3] - t[:3, 3]) < pos_tol * 3:
        return q
    return None


def pose_xyzrpy(x: float, y: float, z: float, roll=0.0, pitch=math.pi, yaw=0.0) -> np.ndarray:
    """Tool pointing down (pitch=pi) by default for table-top grasps."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    t = np.eye(4)
    t[0, 0] = cy * cp
    t[0, 1] = cy * sp * sr - sy * cr
    t[0, 2] = cy * sp * cr + sy * sr
    t[1, 0] = sy * cp
    t[1, 1] = sy * sp * sr + cy * cr
    t[1, 2] = sy * sp * cr - cy * sr
    t[2, 0] = -sp
    t[2, 1] = cp * sr
    t[2, 2] = cp * cr
    t[0, 3] = x
    t[1, 3] = y
    t[2, 3] = z
    return t


def interpolate(q0: Sequence[float], q1: Sequence[float], n: int) -> List[np.ndarray]:
    q0a = np.array(q0, dtype=float)
    q1a = np.array(q1, dtype=float)
    return [q0a + (q1a - q0a) * (i / max(n - 1, 1)) for i in range(n)]
