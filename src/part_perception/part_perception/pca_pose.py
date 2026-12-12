"""Generic 6-DOF pose from a 3D cluster. Frozen in Phase 4: no class-specific
models. The unseen L-bracket uses this same PCA pipeline.
"""

from __future__ import annotations

from typing import Optional, Tuple

import numpy as np


def fit_pca_pose(points: np.ndarray) -> Optional[Tuple[np.ndarray, np.ndarray, float]]:
    """Return (xyz, rotation_3x3, confidence) or None.

    Rotation columns are principal axes, right-handed, z pointing up-ish.
    """
    if points is None or len(points) < 20:
        return None
    pts = np.asarray(points, dtype=float)
    pts = pts[np.isfinite(pts).all(axis=1)]
    if len(pts) < 20:
        return None
    centroid = pts.mean(axis=0)
    centered = pts - centroid
    cov = centered.T @ centered / max(len(pts) - 1, 1)
    eigvals, eigvecs = np.linalg.eigh(cov)
    order = np.argsort(eigvals)[::-1]
    axes = eigvecs[:, order]
    if np.linalg.det(axes) < 0:
        axes[:, 2] *= -1.0
    if axes[2, 2] < 0:
        axes[:, 2] *= -1.0
        axes[:, 0] *= -1.0
    span = pts.max(axis=0) - pts.min(axis=0)
    conf = float(np.clip(len(pts) / 400.0, 0.1, 1.0) * np.clip(span.min() * 10.0, 0.2, 1.0))
    return centroid, axes, conf


def depth_to_points(
    depth: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    depth_scale: float = 1.0,
    max_depth: float = 2.5,
    min_depth: float = 0.2,
    stride: int = 2,
) -> np.ndarray:
    """Project a depth image (meters or raw * scale) to camera-frame XYZ."""
    if depth.ndim == 3:
        depth = depth[:, :, 0]
    h, w = depth.shape
    ys, xs = np.mgrid[0:h:stride, 0:w:stride]
    z = depth[::stride, ::stride].astype(float) * depth_scale
    if z.max() > 20:
        z = z / 1000.0
    mask = (z > min_depth) & (z < max_depth)
    xs = xs[mask]
    ys = ys[mask]
    z = z[mask]
    x = (xs - cx) * z / fx
    y = (ys - cy) * z / fy
    return np.stack([x, y, z], axis=1)
