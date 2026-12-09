"""Synchronous 100 Hz wheel/IMU prediction and 10 Hz LiDAR map correction."""

from dataclasses import dataclass
import math

import numpy as np

from .icp import PlanarICP
from .odometry import Odometry


@dataclass(frozen=True)
class PoseEstimate:
    timestamp_s: float
    pose: tuple[float, float, float]
    forward_speed_m_s: float
    yaw_rate_rad_s: float


class Localization:
    """Estimate the vehicle control point in the coordinate frame of the taught map.

    Call predict() for every synchronized wheel/gyro sample. If a LiDAR frame
    shares its timestamp, call update_lidar() afterwards and then get_estimate().
    Missing or rejected scans leave the predicted pose available to the caller.
    """

    def __init__(self, sensors, reference_map, initial_pose, *, icp=None):
        reference = np.array(reference_map, dtype=float, copy=True)
        if reference.ndim != 2 or reference.shape[1] != 2 or not np.all(np.isfinite(reference)):
            raise ValueError("Expected a finite (N, 2) reference map.")
        if len(reference) < 10:
            raise ValueError("At least 10 reference points are needed for ICP.")
        self._reference = reference
        self._odometry = Odometry(sensors.radius_m, sensors.wheels_in_base, initial_pose)
        self._icp = icp if icp is not None else PlanarICP(sensors.lidar_in_base)
        self._time = None
        self._previous_wheel = None
        self._previous_steer = None
        self._previous_gyro = None
        self._last_scan_time = None

    def predict(self, timestamp_s, wheel_velocities_rad_s, steering_angles_rad, gyro_rad_s):
        """Update from measured wheel velocities and a three-axis body gyro sample."""
        timestamp = float(timestamp_s)
        wheel = np.array(wheel_velocities_rad_s, dtype=float, copy=True)
        steer = np.array(steering_angles_rad, dtype=float, copy=True)
        gyro = np.array(gyro_rad_s, dtype=float, copy=True)
        if not math.isfinite(timestamp) or wheel.shape != (6,) or steer.shape != (2,) or gyro.shape != (3,):
            raise ValueError("Expected time, six wheel speeds, two front angles, and a three-axis gyro.")
        speed = self._odometry.forward_speed(wheel, steer, gyro[2])
        if not np.all(np.isfinite(gyro)):
            raise ValueError("Gyro readings must be finite.")
        if self._time is not None:
            if timestamp <= self._time:
                raise ValueError("Odometry timestamps must strictly increase.")
            self._odometry.update(
                (wheel + self._previous_wheel) / 2,
                (steer + self._previous_steer) / 2,
                (gyro + self._previous_gyro) / 2,
                timestamp - self._time,
            )
        self._time = timestamp
        self._previous_wheel = wheel
        self._previous_steer = steer
        self._previous_gyro = gyro
        self._forward_speed = speed
        return self.get_estimate()

    def update_lidar(self, timestamp_s, scan, *, startup_search=False, reference_map=None):
        """Apply at most one ICP result to the current sensor timestamp."""
        timestamp = float(timestamp_s)
        if self._time is None or not math.isclose(timestamp, self._time, abs_tol=1e-8, rel_tol=0.0):
            raise ValueError("LiDAR timestamp must match the latest wheel/gyro sample.")
        if self._last_scan_time == self._time:
            raise ValueError("A LiDAR frame has already been processed at this timestamp.")

        prior = self._odometry.pose
        reference = self._reference if reference_map is None else reference_map
        corrected, info = self._icp.localize(scan, reference, prior)
        if startup_search and not info["accepted"]:
            # Try both directions around the nominal start without knowing the perturbation.
            matches = []
            for heading_offset in (-15.0, 15.0):
                seed = np.asarray(prior) + [0.0, 0.0, math.radians(heading_offset)]
                pose, match = self._icp.localize(scan, reference, seed)
                yaw_error = math.atan2(math.sin(pose[2] - prior[2]), math.cos(pose[2] - prior[2]))
                if match["accepted"] and abs(yaw_error) <= math.radians(25.0):
                    matches.append((pose, match))
            if matches:
                corrected, info = min(matches, key=lambda item: item[1]["rmse"])
        if info["accepted"]:
            self._odometry.correct_pose(corrected)
        self._last_scan_time = self._time
        return info

    def get_estimate(self):
        """Return a snapshot of the current control-point pose and body velocities."""
        if self._time is None:
            raise RuntimeError("Provide an initial wheel/gyro sample first.")
        return PoseEstimate(
            self._time, tuple(self._odometry.pose.tolist()),
            self._forward_speed,
            float(self._previous_gyro[2]),
        )
