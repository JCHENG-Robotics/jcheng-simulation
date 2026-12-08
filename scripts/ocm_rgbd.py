"""Image-only six-DoF pose for the OCM tagged MuJoCo tray and fixture.

This module has no MuJoCo dependency. It consumes registered RGB and optical-Z
depth, camera intrinsics and manufactured fiducial coordinates in each body.
"""

from dataclasses import dataclass

import numpy as np


RADIUS_M = 0.005
MARKERS = {
    "tray": (
        ((1, 0, 0), (-0.057, -0.038, 0.046)),
        ((0, 1, 0), (0.057, -0.038, 0.046)),
        ((0, 0, 1), (0.057, 0.038, 0.046)),
    ),
    "slot": (
        ((1, 1, 0), (-0.042, -0.057, 0.021)),
        ((0, 1, 1), (0.073, -0.054, 0.021)),
        ((1, 0, 1), (0.073, 0.054, 0.021)),
    ),
}


@dataclass(frozen=True)
class Intrinsics:
    width: int
    height: int
    f: float

    def backproject(self, x, y, z):
        cx, cy = (self.width - 1) / 2, (self.height - 1) / 2
        return np.column_stack(((x - cx) * z / self.f, (y - cy) * z / self.f, z))


@dataclass(frozen=True)
class Estimate:
    transform: np.ndarray
    residual_m: float
    # Conservative policy floor plus fit residual. It is not a calibrated CI.
    uncertainty_m: float
    pixel_counts: tuple[int, ...]


def rigid_fit(local, observed):
    """Return a proper T_camera_object from noncollinear correspondences."""
    a = local - local.mean(axis=0)
    b = observed - observed.mean(axis=0)
    u, _, vt = np.linalg.svd(a.T @ b)
    rotation = vt.T @ np.diag([1, 1, np.linalg.det(vt.T @ u.T)]) @ u.T
    translation = observed.mean(axis=0) - rotation @ local.mean(axis=0)
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = translation
    residual = np.sqrt(np.mean(np.sum((local @ rotation.T + translation - observed) ** 2, axis=1)))
    return transform, float(residual)


def sphere_center(points):
    # Front-surface samples initialize the center behind the image-facing patch.
    # Refine against the known marker radius using only registered depth pixels.
    front = np.median(points, axis=0)
    center = front + front / np.linalg.norm(front) * RADIUS_M * 0.7
    for _ in range(5):
        vectors = center - points
        distances = np.linalg.norm(vectors, axis=1)
        if np.min(distances) < 1e-8:
            return None
        jacobian = vectors / distances[:, None]
        delta, _, rank, singular = np.linalg.lstsq(jacobian, RADIUS_M - distances, rcond=None)
        if rank < 3 or singular[-1] < 0.12 * singular[0]:
            return None
        center += delta
    if np.max(np.abs(np.linalg.norm(center - points, axis=1) - RADIUS_M)) > 0.0009:
        return None
    return center


def estimate(rgb, depth, camera, layout):
    """Fit the visible colored spheres. Missing/ambiguous markers invalidate the pose."""
    shape = (camera.height, camera.width)
    if rgb.shape != (*shape, 3) or depth.shape != shape:
        raise ValueError("RGB and depth must be registered to the calibrated image grid")
    models, centers, counts = [], [], []
    bright = rgb > 125
    dark = rgb < 65
    for color, position in layout:
        mask = np.all(np.where(color, bright, dark), axis=2)
        interior = np.zeros_like(mask)
        interior[1:-1, 1:-1] = (
            mask[1:-1, 1:-1] & mask[1:-1, :-2] & mask[1:-1, 2:]
            & mask[:-2, 1:-1] & mask[2:, 1:-1]
        )
        rows, cols = np.nonzero(interior & np.isfinite(depth) & (depth > 0.10) & (depth < 1.25))
        if len(rows) < 16 or len(rows) > 2800:
            return None
        if np.ptp(rows) > 48 or np.ptp(cols) > 48:
            return None
        z = depth[rows, cols]
        valid = np.abs(z - np.median(z)) < 0.0045
        if np.count_nonzero(valid) < 16:
            return None
        point = sphere_center(camera.backproject(cols[valid], rows[valid], z[valid]))
        if point is None:
            return None
        models.append(position)
        centers.append(point)
        counts.append(int(np.count_nonzero(valid)))
    local, centers = np.asarray(models), np.asarray(centers)
    if np.linalg.matrix_rank(local - local.mean(axis=0)) < 2:
        return None
    transform, residual = rigid_fit(local, centers)
    if residual > 0.0009:
        return None
    return Estimate(transform, residual, 0.00035 + 2.0 * residual, tuple(counts))
