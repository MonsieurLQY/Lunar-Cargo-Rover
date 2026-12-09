"""Planar wheel and gyro odometry for six independently driven wheels."""

import math

import numpy as np


def wrap_angle(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


class Odometry:
    """Estimate pose at the rear-four-wheel control reference point."""

    def __init__(self, radius_m, wheels_in_base, initial_pose):
        if not math.isfinite(radius_m) or radius_m <= 0:
            raise ValueError("Wheel radius must be positive and finite.")
        wheels = np.array(wheels_in_base, dtype=float, copy=True)
        if wheels.shape != (6, 2) or not np.all(np.isfinite(wheels)):
            raise ValueError("Expected six finite wheel centers relative to the control point.")
        self.radius_m = float(radius_m)
        self._wheel_x, self._wheel_y = wheels.T
        self.correct_pose(initial_pose)

    @property
    def pose(self):
        return self._pose.copy()

    def correct_pose(self, pose):
        value = np.array(pose, dtype=float, copy=True)
        if value.shape != (3,) or not np.all(np.isfinite(value)):
            raise ValueError("Expected a finite (x, y, yaw).")
        value[2] = wrap_angle(value[2])
        self._pose = value

    def forward_speed(self, wheel_velocity, steer, yaw_rate):
        wheel_velocity = np.asarray(wheel_velocity, dtype=float)
        steer = np.asarray(steer, dtype=float)
        if wheel_velocity.shape != (6,) or steer.shape != (2,):
            raise ValueError("Expected six wheel speeds and two front steer angles.")
        if not np.all(np.isfinite(wheel_velocity)) or not np.all(np.isfinite(steer)) or not math.isfinite(yaw_rate):
            raise ValueError("Expected finite wheel and gyro inputs.")
        steer = np.r_[steer, 0.0, 0.0, 0.0, 0.0]
        cos_steer, sin_steer = np.cos(steer), np.sin(steer)
        rotation_term = yaw_rate * (-self._wheel_y * cos_steer + self._wheel_x * sin_steer)
        # Solve the six scalar rolling constraints for body-forward speed.
        # Lateral speed at the control point is assumed small.
        return float(cos_steer @ (self.radius_m * wheel_velocity - rotation_term)
                     / (cos_steer @ cos_steer))

    def update(self, wheel_velocity, steer, gyro, dt):
        gyro = np.asarray(gyro, dtype=float)
        if gyro.shape != (3,) or not np.all(np.isfinite(gyro)):
            raise ValueError("Expected a finite three-axis body gyro sample.")
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError("Time delta must be positive and finite.")
        speed = self.forward_speed(wheel_velocity, steer, gyro[2])
        heading = self._pose[2] + gyro[2] * dt / 2
        self._pose += [speed * math.cos(heading) * dt,
                       speed * math.sin(heading) * dt, gyro[2] * dt]
        self._pose[2] = wrap_angle(self._pose[2])
        return self.pose
