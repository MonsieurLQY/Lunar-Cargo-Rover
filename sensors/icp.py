"""NumPy-only, point-to-point 2D ICP for LiDAR scans in the rover project."""

import math

import numpy as np


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s], [s, c]])


def nearest_matches(source, target):
    """Find the target index and squared distance of each nearest neighbour."""
    indices = np.empty(len(source), dtype=int)
    distances = np.empty(len(source))
    # Limit the temporary matrix size if a denser reference map is loaded.
    target_block_size = 2048
    for start in range(0, len(source), 256):
        stop = min(start + 256, len(source))
        block = source[start:stop]
        best = np.full(len(block), np.inf)
        best_indices = np.zeros(len(block), dtype=int)
        rows = np.arange(len(block))
        for target_start in range(0, len(target), target_block_size):
            candidate = target[target_start:target_start + target_block_size]
            distances2 = np.square(block[:, None, 0] - candidate[None, :, 0])
            distances2 += np.square(block[:, None, 1] - candidate[None, :, 1])
            local_indices = np.argmin(distances2, axis=1)
            local_distances = distances2[rows, local_indices]
            better = local_distances < best
            best[better] = local_distances[better]
            best_indices[better] = local_indices[better] + target_start
        indices[start:stop] = best_indices
        distances[start:stop] = best
    return indices, distances


def fitted_motion(source, target):
    """Least-squares proper rotation and translation for paired 2D points."""
    source_center = source.mean(axis=0)
    target_center = target.mean(axis=0)
    covariance = (source - source_center).T @ (target - target_center)
    u, _, vt = np.linalg.svd(covariance)
    if np.linalg.det(vt.T @ u.T) < 0:
        vt[-1] *= -1
    r = vt.T @ u.T
    return r, target_center - r @ source_center


class PlanarICP:
    def __init__(
        self, lidar_in_base, max_match_m=0.65, min_pairs=10, min_inlier_ratio=0.60,
        max_rmse_m=0.12, max_iterations=65,
    ):
        self.lidar_in_base = np.array(lidar_in_base, dtype=float, copy=True)
        if self.lidar_in_base.shape != (3,) or not np.all(np.isfinite(self.lidar_in_base)):
            raise ValueError("lidar_in_base must be a finite planar pose.")
        if (not np.isfinite(max_match_m) or max_match_m <= 0 or min_pairs < 3
                or not 0 < min_inlier_ratio <= 1 or not np.isfinite(max_rmse_m)
                or max_rmse_m <= 0 or max_iterations < 1):
            raise ValueError("Invalid ICP limits.")
        self.max_match2 = max_match_m ** 2
        self.min_pairs = min_pairs
        self.min_ratio = min_inlier_ratio
        self.max_rmse = max_rmse_m
        self.max_iterations = max_iterations

    @staticmethod
    def _points(points):
        array = np.asarray(points, dtype=float)
        if array.ndim != 2 or array.shape[1] != 2:
            raise ValueError("Expected an (N, 2) point array.")
        return array[np.all(np.isfinite(array), axis=1)]

    def localize(self, scan, reference_map, initial_pose):
        """Return a base-frame pose estimate in the map and match diagnostics.

        An unsuccessful match returns the initial pose. LiDAR extrinsics are
        applied before matching, so all pose arguments name the control point.
        """
        initial = np.array(initial_pose, dtype=float, copy=True)
        if initial.shape != (3,) or not np.all(np.isfinite(initial)):
            raise ValueError("initial_pose must be a finite (x, y, yaw) pose.")
        initial[2] = wrap(initial[2])
        scan = self._points(scan)
        reference = self._points(reference_map)
        info = dict(converged=False, accepted=False, rmse=float("inf"),
                    iterations=0, inlier_ratio=0.0, reason="too_few_points")
        if min(len(scan), len(reference)) < self.min_pairs:
            return initial, info

        xy_lidar, yaw_lidar = self.lidar_in_base[:2], self.lidar_in_base[2]
        source_base = scan @ rotation(yaw_lidar).T + xy_lidar
        angle = initial[2]
        offset = initial[:2].copy()
        info["reason"] = "iteration_limit"
        for iteration in range(1, self.max_iterations + 1):
            current = source_base @ rotation(angle).T + offset
            indices, squared = nearest_matches(current, reference)
            mask = squared <= self.max_match2
            info["iterations"] = iteration
            if mask.sum() < self.min_pairs:
                info["reason"] = "too_few_matches"
                break
            update_r, update_t = fitted_motion(current[mask], reference[indices[mask]])
            update_yaw = math.atan2(update_r[1, 0], update_r[0, 0])
            next_offset = update_r @ offset + update_t
            position_step = np.linalg.norm(next_offset - offset)
            offset = next_offset
            angle = wrap(angle + update_yaw)
            if position_step < 1e-4 and abs(update_yaw) < 1e-4:
                info["converged"] = True
                break

        current = source_base @ rotation(angle).T + offset
        _, squared = nearest_matches(current, reference)
        mask = squared <= self.max_match2
        info["inlier_ratio"] = float(mask.mean())
        if mask.any():
            info["rmse"] = float(np.sqrt(np.mean(squared[mask])))
        if not info["converged"]:
            return initial, info
        if mask.sum() < self.min_pairs or info["inlier_ratio"] < self.min_ratio:
            info["reason"] = "low_overlap"
            return initial, info
        if info["rmse"] > self.max_rmse:
            info["reason"] = "high_residual"
            return initial, info
        if np.linalg.norm(offset - initial[:2]) > 1.0 or abs(wrap(angle - initial[2])) > math.radians(20):
            info["reason"] = "large_correction"
            return initial, info

        info.update(accepted=True, reason="ok")
        return np.array([*offset, angle]), info
