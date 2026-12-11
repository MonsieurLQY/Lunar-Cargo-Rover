"""Linear time-varying MPC for forward tracking of a planar reference path."""

from dataclasses import dataclass
from pathlib import Path
from time import perf_counter

import numpy as np
import yaml

from .kinematics import VehicleParams, wrap_to_pi
from .reference_path import ReferencePath


@dataclass(frozen=True)
class MPCConfig:
    dt: float
    horizon: int
    max_iterations: int
    tolerance: float
    longitudinal_weight: float
    lateral_weight: float
    heading_weight: float
    speed_weight: float
    yaw_rate_weight: float
    speed_change_weight: float
    yaw_rate_change_weight: float
    terminal_weight: float
    lateral_acceleration: float
    yaw_time_constant: float

    @classmethod
    def load(cls, path: Path = Path(__file__).with_name("config.yaml")) -> "MPCConfig":
        return cls(**yaml.safe_load(path.read_text(encoding="utf-8"))["mpc"])


@dataclass(frozen=True)
class MPCResult:
    v: float
    omega: float
    status: str
    solve_ms: float
    iterations: int


class MPCController:
    def __init__(self, vehicle: VehicleParams, config: MPCConfig | None = None):
        self.config = cfg = config if config is not None else MPCConfig.load()
        self.kappa_max = vehicle.max_curvature
        self.max_speed = min(vehicle.max_speed, vehicle.max_yaw_rate / self.kappa_max)
        n = cfg.horizon
        self._plan = np.zeros((n, 2))
        self._difference = np.eye(2 * n) - np.eye(2 * n, k=-2)
        # Internally scale angular speed by maximum curvature so both inputs
        # have comparable units and the feasible set is a triangle.
        self._input_weights = np.tile([cfg.speed_weight, cfg.yaw_rate_weight * self.kappa_max**2], n)
        self._change_weights = np.tile(
            [cfg.speed_change_weight, cfg.yaw_rate_change_weight * self.kappa_max**2], n
        )
        self._regularizer = np.diag(self._input_weights) + (
            self._difference.T @ (self._change_weights[:, None] * self._difference)
        )
        self._state_weights = np.tile(
            [cfg.longitudinal_weight, cfg.lateral_weight, cfg.heading_weight], n
        )
        self._state_weights[-3:] *= cfg.terminal_weight
        self._yaw_decay = np.exp(-cfg.dt / cfg.yaw_time_constant)
        self._yaw_integral = cfg.yaw_time_constant * (1 - self._yaw_decay)

    @staticmethod
    def _project(plan: np.ndarray, speed_limit: float) -> np.ndarray:
        """Euclidean projection onto 0 <= v <= limit and |omega / kappa_max| <= v."""
        controls = plan.reshape(-1, 2)
        speed, turn = controls.T
        magnitude = np.abs(turn)
        speed = np.clip(np.where(magnitude > speed, (speed + magnitude) / 2, speed), 0, speed_limit)
        return np.column_stack((speed, np.clip(turn, -speed, speed))).ravel()

    def _reference(self, path: ReferencePath, progress: float, cruise_speed: float,
                   stop_distance: float) -> tuple[np.ndarray, np.ndarray]:
        cfg = self.config
        distance = np.empty(cfg.horizon + 1)
        distance[0] = np.clip(progress, 0.0, path.length)
        for i in range(cfg.horizon):
            remaining = path.length - distance[i]
            left = max(0.0, distance[i] - 0.4)
            right = min(path.length, distance[i] + 0.4)
            yaw_change = np.diff(np.interp([left, right], path.s, path.yaw))[0]
            curvature = abs(yaw_change) / max(right - left, 1e-6)
            curve_speed = np.sqrt(cfg.lateral_acceleration / max(curvature, 1e-6))
            speed = min(cruise_speed, curve_speed, max(0.12, remaining))
            if remaining <= stop_distance:
                speed = 0.0
            distance[i + 1] = min(distance[i] + cfg.dt * speed, path.length)
        poses = np.column_stack([
            np.interp(distance, path.s, values)
            for values in (path.points[:, 0], path.points[:, 1], path.yaw)
        ])
        speeds = np.diff(distance) / cfg.dt
        turns = np.diff(poses[:, 2]) / (cfg.dt * self.kappa_max)
        return poses, np.column_stack((speeds, np.clip(turns, -speeds, speeds)))

    def _prediction(self, pose: np.ndarray, yaw_rate: float, reference: np.ndarray,
                    inputs: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Condense the Euler model around the reference into offset + gain @ inputs."""
        cfg = self.config
        error = pose - reference[0]
        error[2] = wrap_to_pi(error[2])
        offsets = np.empty((cfg.horizon, 3))
        gains = np.empty((cfg.horizon, 3, 2 * cfg.horizon))
        sensitivity = np.zeros((4, 2 * cfg.horizon))
        # A first-order yaw response models the turn actuator and tire lag.
        yaw_command_integral = cfg.dt - self._yaw_integral
        for i, (speed, turn) in enumerate(inputs):
            heading = reference[i, 2]
            forward = np.array([np.cos(heading), np.sin(heading)])
            lateral = np.array([-forward[1], forward[0]])
            yaw_coupling = cfg.dt * speed * lateral
            error[:2] += yaw_coupling * error[2] + cfg.dt * speed * forward
            yaw_command = self.kappa_max * turn
            error[2] += self._yaw_integral * yaw_rate + yaw_command_integral * yaw_command
            yaw_rate = self._yaw_decay * yaw_rate + (1 - self._yaw_decay) * yaw_command
            error -= reference[i + 1] - reference[i]
            sensitivity[:2] += yaw_coupling[:, None] * sensitivity[2]
            sensitivity[:2, 2 * i] = cfg.dt * forward
            sensitivity[2] += self._yaw_integral * sensitivity[3]
            sensitivity[2, 2 * i + 1] = yaw_command_integral * self.kappa_max
            sensitivity[3] *= self._yaw_decay
            sensitivity[3, 2 * i + 1] = (1 - self._yaw_decay) * self.kappa_max

            next_heading = reference[i + 1, 2]
            c, s = np.cos(next_heading), np.sin(next_heading)
            frame = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
            gains[i] = frame @ sensitivity[:3]
            offsets[i] = frame @ error
        gain = gains.reshape(3 * cfg.horizon, -1)
        return offsets.ravel() - gain @ inputs.ravel(), gain

    def compute(self, pose, path: ReferencePath, progress: float, cruise_speed: float,
                previous_control: tuple[float, float] = (0.0, 0.0),
                *, yaw_rate: float = 0.0, stop_distance: float = 0.04) -> MPCResult:
        """Optimize future (v, omega) and return only the first control pair."""
        started = perf_counter()
        pose = np.asarray(pose, dtype=float)
        v_prev, omega_prev = previous_control
        if pose.shape != (3,) or not np.isfinite(
            [*pose, progress, cruise_speed, v_prev, omega_prev, yaw_rate, stop_distance]
        ).all():
            return self._finish(started, "invalid_input")
        speed_limit = float(np.clip(cruise_speed, 0.0, self.max_speed))
        reference, inputs = self._reference(path, progress, speed_limit, stop_distance)
        offset, gain = self._prediction(pose, yaw_rate, reference, inputs)
        previous = np.zeros(2 * self.config.horizon)
        previous[:2] = (v_prev, omega_prev / self.kappa_max)
        hessian = self._regularizer + gain.T @ (self._state_weights[:, None] * gain)
        gradient_offset = (
            gain.T @ (self._state_weights * offset)
            - self._input_weights * inputs.ravel()
            - self._difference.T @ (self._change_weights * previous)
        )
        # The maximum absolute row sum bounds the spectral norm of this symmetric Hessian.
        step = 1.0 / np.max(np.sum(np.abs(hessian), axis=1))
        plan = self._project(np.vstack((self._plan[1:], self._plan[-1])), speed_limit)
        accelerated = plan
        momentum = 1.0
        for iteration in range(1, self.config.max_iterations + 1):
            updated = self._project(
                accelerated - step * (hessian @ accelerated + gradient_offset), speed_limit
            )
            residual = updated - self._project(
                updated - step * (hessian @ updated + gradient_offset), speed_limit
            )
            if np.max(np.abs(residual)) <= step * self.config.tolerance:
                self._plan = updated.reshape(-1, 2)
                return MPCResult(float(updated[0]), float(updated[1] * self.kappa_max),
                                 "solved", (perf_counter() - started) * 1000, iteration)
            next_momentum = (1 + np.sqrt(1 + 4 * momentum**2)) / 2
            accelerated = updated + ((momentum - 1) / next_momentum) * (updated - plan)
            plan, momentum = updated, next_momentum
        return self._finish(started, "iteration_limit", self.config.max_iterations)

    def _finish(self, started: float, status: str, iterations: int = 0) -> MPCResult:
        self._plan.fill(0.0)
        return MPCResult(0.0, 0.0, status, (perf_counter() - started) * 1000, iterations)
