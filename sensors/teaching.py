"""Build a taught route and point-cloud map from sensor observations."""

import math

import numpy as np

from .icp import PlanarICP
from .localization import Localization
from .mapping import PointCloudMapper
from .odometry import wrap_angle


class TeachingOdometry:
    """Track the control point in a frame defined by the first LiDAR scan."""

    def __init__(self, sensors, initial_scan):
        self.mapper = PointCloudMapper(sensors.lidar_in_base)
        self.keyframe_pose = np.zeros(3)
        self.mapper.add_scan(initial_scan, self.keyframe_pose)
        self.submap = self.mapper.get_map()
        # Consecutive frames have a close wheel/gyro prior. Exclude new obstacles
        # and grazing rays from correspondences until they enter the submap.
        icp = PlanarICP(sensors.lidar_in_base, max_match_m=0.25, max_rmse_m=0.10)
        self.localizer = Localization(sensors, self.submap, self.keyframe_pose, icp=icp)
        self.last_match_time = 0.0
        self.accepted_scans = 1

    def observe(self, timestamp, wheel, steer, gyro, scan=None):
        self.localizer.predict(timestamp, wheel, steer, gyro)
        if scan is not None and timestamp > 0.0:
            match = self.localizer.update_lidar(timestamp, scan, reference_map=self.submap)
            if match["accepted"]:
                self.last_match_time = timestamp
                self.accepted_scans += 1
                pose = np.asarray(self.localizer.get_estimate().pose)
                distance = np.linalg.norm(pose[:2] - self.keyframe_pose[:2])
                turn = abs(wrap_angle(pose[2] - self.keyframe_pose[2]))
                if distance >= 0.30 or turn >= math.radians(10):
                    self.mapper.add_scan(scan, pose)
                    self.keyframe_pose = pose
                    self.submap = self.mapper.get_map(recent=8)
        return self.localizer.get_estimate()
