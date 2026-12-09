"""Accumulate LiDAR-local scans in a fixed planar map frame."""

import math
from pathlib import Path

import numpy as np


def transform_points(points, pose):
    """Apply a planar pose (x, y, yaw) to a finite (N, 2) point array."""
    points = np.asarray(points, dtype=float)
    pose = np.asarray(pose, dtype=float)
    if points.ndim != 2 or points.shape[1] != 2 or not np.all(np.isfinite(points)):
        raise ValueError("Expected a finite (N, 2) point array.")
    if pose.shape != (3,) or not np.all(np.isfinite(pose)):
        raise ValueError("Expected a finite (x, y, yaw) pose.")
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    rotation = np.array([[c, -s], [s, c]])
    return points @ rotation.T + [x, y]


class PointCloudMapper:
    """Build a grid-downsampled map using poses at the vehicle control point."""

    def __init__(self, lidar_in_base, cell_size_m=0.05):
        if not math.isfinite(cell_size_m) or cell_size_m <= 0:
            raise ValueError("cell_size_m must be positive and finite.")
        self._lidar_in_base = np.array(lidar_in_base, dtype=float, copy=True)
        transform_points(np.empty((0, 2)), self._lidar_in_base)
        self.cell_size_m = float(cell_size_m)
        self._scans = []

    def add_scan(self, scan, pose):
        """Apply T_map_base @ T_base_lidar and store the full transformed frame."""
        points_in_base = transform_points(scan, self._lidar_in_base)
        points_in_map = transform_points(points_in_base, pose)
        if len(points_in_map):
            self._scans.append(points_in_map)
        return points_in_map.copy()

    def get_map(self, *, recent: int | None = None):
        """Return one centroid per occupied square cell, in metres."""
        if not self._scans:
            return np.empty((0, 2), dtype=float)
        scans = self._scans if recent is None else self._scans[-recent:]
        points = np.concatenate(scans)
        cells = np.floor(points / self.cell_size_m).astype(np.int64)
        _, indices = np.unique(cells, axis=0, return_inverse=True)
        indices = indices.ravel()
        counts = np.bincount(indices)
        sums = np.column_stack([
            np.bincount(indices, weights=points[:, axis]) for axis in range(2)
        ])
        return sums / counts[:, None]

    def save(self, path):
        with Path(path).open("wb") as stream:
            np.save(stream, self.get_map(), allow_pickle=False)

    @staticmethod
    def load(path):
        points = np.load(path, allow_pickle=False)
        if points.ndim != 2 or points.shape[1] != 2 or not np.all(np.isfinite(points)):
            raise ValueError("The file must contain a finite (N, 2) point array.")
        return points
