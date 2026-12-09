"""Planar LiDAR ray sampling in the navigation sensor's local XY plane."""

import mujoco
import numpy as np


class PlanarLidar:
    def __init__(self, model, site_name="lidar_front_top", ray_count=360, max_range_m=10.0):
        if ray_count < 1 or not np.isfinite(max_range_m) or max_range_m <= 0:
            raise ValueError("Expected positive ray count and range.")
        self._model = model
        self._site_id = model.site(site_name).id
        self.max_range_m = float(max_range_m)
        theta = np.arange(ray_count) * (2 * np.pi / ray_count)
        self._directions = np.column_stack([np.cos(theta), np.sin(theta), np.zeros(ray_count)])
        roots = [model.body(name).id for name in ("rover", "cargo")]
        self._vehicle_geom = np.isin(model.body_rootid[model.geom_bodyid], roots)
        self._groups = np.ones(6, dtype=np.uint8)
        self._groups[5] = 0  # Scene helpers and route markers.
        self._visual_horizon = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "lunar_horizon")

    def scan_ranges(self, data):
        """Return 360 (default) distances and a mask identifying vehicle returns."""
        site = data.site(self._site_id)
        rays = self._directions @ site.xmat.reshape(3, 3).T
        ranges = np.full(len(rays), np.nan)
        self_hits = np.zeros(len(rays), dtype=bool)
        geom_id = np.empty(1, dtype=np.int32)
        for i, ray in enumerate(rays):
            distance = mujoco.mj_ray(
                self._model, data, site.xpos, ray, self._groups, True, self._visual_horizon, geom_id
            )
            if 0 < distance <= self.max_range_m:
                if self._vehicle_geom[geom_id[0]]:
                    self_hits[i] = True
                else:
                    ranges[i] = distance
        return ranges, self_hits

    def scan_with_self_hits(self, data):
        """Return environment points in the LiDAR frame and the self-hit ray mask."""
        ranges, self_hits = self.scan_ranges(data)
        valid = np.isfinite(ranges)
        return self._directions[valid, :2] * ranges[valid, None], self_hits

    def scan(self, data):
        """Return only environment points, in the LiDAR frame, as an (N, 2) array."""
        points, _ = self.scan_with_self_hits(data)
        return points
