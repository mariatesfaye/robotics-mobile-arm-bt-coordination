"""Generic part pose and grasp from depth points. Frozen in Phase 4: no
class-specific models. The unseen L-bracket uses this same pipeline.

Steps: back-project the depth image, move it to the world frame, keep only what
stands on the tray, take the largest cluster, fit the pose with PCA, then search
for a pair of opposite edges that the parallel gripper can close on.
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np

CELL = 0.004  # footprint grid, m
YAW_STEPS = 36  # grasp search every 5 degrees; coarser steps leave the jaws skewed


def depth_to_points(
    depth: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    max_depth: float = 2.5,
    min_depth: float = 0.2,
    stride: int = 1,
) -> np.ndarray:
    """Project a metric depth image to XYZ in the camera optical frame."""
    if depth.ndim == 3:
        depth = depth[:, :, 0]
    h, w = depth.shape
    ys, xs = np.mgrid[0:h:stride, 0:w:stride]
    z = depth[::stride, ::stride].astype(float)
    mask = np.isfinite(z) & (z > min_depth) & (z < max_depth)
    xs, ys, z = xs[mask], ys[mask], z[mask]
    return np.stack([(xs - cx) * z / fx, (ys - cy) * z / fy, z], axis=1)


def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def segment_part(
    points: np.ndarray,
    tray_z: float,
    x_range: Tuple[float, float],
    y_range: Tuple[float, float],
    clearance: float = 0.016,
    max_height: float = 0.15,
) -> Optional[np.ndarray]:
    """Largest cluster standing on the tray inside the dock volume (world frame)."""
    p = points
    keep = (
        (p[:, 0] > x_range[0])
        & (p[:, 0] < x_range[1])
        & (p[:, 1] > y_range[0])
        & (p[:, 1] < y_range[1])
        & (p[:, 2] > tray_z + clearance)
        & (p[:, 2] < tray_z + max_height)
    )
    p = p[keep]
    if len(p) < 20:
        return None
    ij = np.floor((p[:, :2] - p[:, :2].min(axis=0)) / (2 * CELL)).astype(int)
    occupied = {}
    for n, key in enumerate(map(tuple, ij)):
        occupied.setdefault(key, []).append(n)
    best: list = []
    while occupied:
        key, members = occupied.popitem()
        stack, cluster = [key], list(members)
        while stack:
            i, j = stack.pop()
            for nb in [(i + a, j + b) for a in (-1, 0, 1) for b in (-1, 0, 1)]:
                if nb in occupied:
                    cluster += occupied.pop(nb)
                    stack.append(nb)
        if len(cluster) > len(best):
            best = cluster
    return p[best] if len(best) >= 20 else None


def footprint(points: np.ndarray) -> np.ndarray:
    """One XY sample per occupied grid cell, so dense image areas do not bias the fit."""
    return (np.unique(np.floor(points[:, :2] / CELL), axis=0) + 0.5) * CELL


def fit_pca_pose(points: np.ndarray) -> Optional[Tuple[np.ndarray, np.ndarray, float]]:
    """Return (xyz, rotation_3x3, confidence) or None.

    The part rests on the tray, so z is up and PCA of the footprint gives the yaw.
    """
    if points is None:
        return None
    pts = np.asarray(points, dtype=float)
    pts = pts[np.isfinite(pts).all(axis=1)]
    if len(pts) < 20:
        return None
    xy = footprint(pts)
    if len(xy) < 5:
        return None
    centre = xy.mean(axis=0)
    _, vecs = np.linalg.eigh(np.cov((xy - centre).T))
    yaw = math.atan2(vecs[1, 1], vecs[0, 1])
    yaw = (yaw + math.pi / 2) % math.pi - math.pi / 2  # an axis has no direction
    c, s = math.cos(yaw), math.sin(yaw)
    rot = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    top = np.percentile(pts[:, 2], 98)
    conf = float(np.clip(len(pts) / 400.0, 0.1, 1.0))
    return np.array([centre[0], centre[1], top]), rot, conf


def find_grasp(
    points: np.ndarray,
    centre: np.ndarray,
    yaw0: float,
    max_opening: float = 0.088,
    finger_width: float = 0.022,
) -> Optional[Tuple[float, float, float, float]]:
    """Best parallel-jaw grasp (x, y, yaw, width) on any footprint shape.

    For each yaw and each offset along the fingers, the slab of points between the
    jaws gives the width. Straight edges, a narrow width and a grasp near the
    centroid are preferred.
    """
    xy = footprint(points) - centre[:2]
    best, best_cost = None, math.inf
    half = finger_width / 2 + 0.002
    for k in range(YAW_STEPS):
        yaw = yaw0 + k * math.pi / YAW_STEPS
        c, s = math.cos(yaw), math.sin(yaw)
        v = c * xy[:, 0] + s * xy[:, 1]  # along the finger width
        u = -s * xy[:, 0] + c * xy[:, 1]  # closing direction
        for v0 in np.arange(-0.06, 0.0601, 0.005):
            strips = []
            for a, b in ((-half, -half / 3), (-half / 3, half / 3), (half / 3, half)):
                inside = u[(v - v0 >= a) & (v - v0 < b)]
                if len(inside) < 2:
                    break
                strips.append((inside.min(), inside.max()))
            if len(strips) < 3:
                continue
            lo, hi = np.array(strips).T
            width = hi.max() - lo.min() + CELL
            if not 0.015 < width < max_opening:
                continue
            u0 = (hi.max() + lo.min()) / 2
            unevenness = np.ptp(lo) + np.ptp(hi)
            cost = 2.0 * unevenness + 0.5 * width + 0.6 * math.hypot(v0, u0) + 0.002 * min(k, YAW_STEPS - k) * 12 / YAW_STEPS
            if cost < best_cost:
                best_cost = cost
                x = centre[0] + c * v0 - s * u0
                y = centre[1] + s * v0 + c * u0
                best = (float(x), float(y), float(yaw), float(width))
    return best
