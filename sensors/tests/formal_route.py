"""Physical MuJoCo drive and sampling helpers for the three-obstacle route."""

from copy import copy
from pathlib import Path
import os
from dataclasses import dataclass
import math

import mujoco
import numpy as np

from sensors.lidar import PlanarLidar
from sensors.odometry import Odometry, wrap_angle
from sensors.readings import RoverSensors

SENSOR_DT = 0.01
SCAN_EVERY = 10
SPEED = 0.60
CURVATURE = 0.40
STAGES = (
    ("straight_1", 2.0, 0.0),
    ("left_90", 90.0, CURVATURE),
    ("straight_2", 1.6, 0.0),
    ("right_60", 60.0, -CURVATURE),
    ("straight_3", 1.8, 0.0),
    ("left_45", 45.0, CURVATURE),
    ("straight_4", 1.2, 0.0),
    ("stop", 0.40, 0.0),
)
TURN_OFFSETS = {"straight_1": 3.8, "straight_2": 3.8, "straight_3": 3.8}


@dataclass
class Drive:
    times: np.ndarray
    wheels: np.ndarray
    steer: np.ndarray
    gyro: np.ndarray
    truth: np.ndarray
    scans: dict
    self_hits: dict
    ends: dict
    checks: list
    acceleration: np.ndarray
    wheel_angles: np.ndarray


def model_for_scene(obstacles=()):
    spec = mujoco.MjSpec.from_file(os.path.relpath(Path(__file__).parent / "model" / "rover.xml"))
    for name, center, size, geom_type in obstacles:
        spec.worldbody.add_geom(
            name=name, type=geom_type, pos=[*center, size[-1]], size=size,
            rgba=[0.64, 0.48, 0.35, 1.0],
        )
    return spec.compile()


def truth_pose(data, sensors):
    site = data.site(sensors.control_site)
    rotation = site.xmat.reshape(3, 3)
    return np.r_[site.xpos[:2], math.atan2(rotation[1, 0], rotation[0, 0])]


def command_drive(data, sensors, speed, curvature):
    """Test-only forward Ackermann commands at the vehicle control point."""
    x, y = sensors.wheels_in_base.T
    yaw_rate = speed * curvature
    vx, vy = speed - yaw_rate * y, yaw_rate * x
    steer = np.r_[np.arctan2(vy[:2], vx[:2]), np.zeros(4)]
    if np.any(np.abs(steer) > sensors.max_steer_rad):
        raise ValueError("Test route exceeds the inner wheel's steering limit.")
    wheel = (vx * np.cos(steer) + vy * np.sin(steer)) / sensors.radius_m
    if np.any(np.abs(wheel) > sensors.max_wheel_rad_s):
        raise ValueError("Test route exceeds the wheel speed limit.")
    for joint, velocity in zip(sensors.wheel_joints, wheel):
        data.actuator(joint.replace("wheel_", "drive_", 1)).ctrl[0] = velocity
    for joint, angle in zip(sensors.steer_joints, steer):
        data.actuator(joint.replace("steer_", "steer_act_", 1)).ctrl[0] = angle


def check_forward_block(model, data, obstacle_id, chosen, steps, sensors, lidar):
    origin = data.site(sensors.lidar_site)
    ray = np.ascontiguousarray(origin.xmat.reshape(3, 3)[:, 0])
    match = np.empty(1, dtype=np.int32)
    distance = mujoco.mj_ray(model, data, origin.xpos, ray, None, True, -1, match)
    if match[0] != obstacle_id or not 0 < distance <= lidar.max_range_m:
        raise AssertionError(f"Forward ray missed {model.geom(obstacle_id).name}.")
    copied = copy(data)
    for tick in range(1, round(12 / SENSOR_DT) + 1):
        mujoco.mj_step(model, copied, nstep=steps)
        contacts = np.intersect1d(copied.contact.geom, chosen)
        if len(contacts):
            if obstacle_id not in contacts:
                raise AssertionError("Straight continuation contacted a different obstacle.")
            return distance, tick * SENSOR_DT
    raise AssertionError("Straight continuation reached no obstacle.")


def collect(model, sensors, capture=False, shift=(0.0, 0.0), turn_obstacles=None):
    """Collect simulated measurements without feeding truth to the motion script."""
    data = mujoco.MjData(model)
    for name in ("rover_pose", "cargo_pose"):
        data.joint(name).qpos[:2] += shift
    steps = round(SENSOR_DT / model.opt.timestep)
    if steps < 1 or not np.isclose(steps * model.opt.timestep, SENSOR_DT):
        raise ValueError("Physics step must divide the sensor period.")
    mujoco.mj_step(model, data, nstep=round(1.0 / model.opt.timestep))
    mujoco.mj_forward(model, data)
    lidar = PlanarLidar(model, sensors.lidar_site)
    tracker = Odometry(sensors.radius_m, sensors.wheels_in_base, sensors.initial_pose)
    obstacle_ids = np.array([i for i in range(model.ngeom)
                             if model.geom(i).name.startswith("test_")], dtype=int)
    physical_parts = np.flatnonzero((model.geom_bodyid != 0) & (model.geom_contype != 0))
    named_turns = {} if turn_obstacles is None else {
        stage: model.geom(name).id for stage, name in turn_obstacles.items()
    }
    clearances = dict.fromkeys(named_turns.values(), 2.0)
    scans, self_hits, ends, checks = {}, {}, {}, []
    times, wheel_samples, steer_samples, gyro_samples, truth = [], [], [], [], []
    start_time = data.time
    tick = 0
    acceleration, wheel_angles = [], []

    def record():
        angles, wheel, steer = sensors.read_encoders(data)
        acc, gyro = sensors.read_imu(data)
        if capture:
            acceleration.append(acc)
            wheel_angles.append(angles)
            times.append(data.time - start_time)
            wheel_samples.append(wheel)
            steer_samples.append(steer)
            gyro_samples.append(gyro)
            truth.append(truth_pose(data, sensors))
            if tick % SCAN_EVERY == 0:
                scans[tick], hit_mask = lidar.scan_with_self_hits(data)
                self_hits[tick] = int(hit_mask.sum())
                for geom in clearances:
                    clearances[geom] = min(
                        clearances[geom],
                        *(mujoco.mj_geomDistance(model, data, int(part), geom, 2.0, None)
                          for part in physical_parts),
                    )
        return wheel, steer, gyro

    prev_wheel, prev_steer, prev_gyro = record()
    for stage, goal, curvature in STAGES:
        start = truth_pose(data, sensors)
        command_drive(data, sensors, 0.0 if stage == "stop" else SPEED, curvature)
        travelled = turn = 0.0
        for step in range(1, round(22.0 / SENSOR_DT)):
            mujoco.mj_step(model, data, nstep=steps)
            mujoco.mj_forward(model, data)
            touched = np.intersect1d(data.contact.geom, obstacle_ids)
            if len(touched):
                names = ", ".join(model.geom(int(i)).name for i in touched)
                raise RuntimeError(f"{stage} contacted {names} at {truth_pose(data, sensors)}.")
            tick += 1
            wheel, steer, gyro = record()
            yaw_rate = (gyro[2] + prev_gyro[2]) / 2
            forward_speed = tracker.forward_speed(
                (wheel + prev_wheel) / 2, (steer + prev_steer) / 2, yaw_rate
            )
            travelled += forward_speed * SENSOR_DT
            turn += yaw_rate * SENSOR_DT
            prev_wheel, prev_steer, prev_gyro = wheel, steer, gyro
            if stage == "stop":
                done = step * SENSOR_DT >= goal
            elif curvature:
                done = abs(math.degrees(turn)) >= goal and turn * curvature > 0
            else:
                done = travelled >= goal
            if done:
                break
        else:
            raise RuntimeError(f"Route stage timed out: {stage}.")
        end = truth_pose(data, sensors)
        ends[stage] = (float(data.time - start_time), end,
                       float(np.rad2deg(wrap_angle(end[2] - start[2]))))
        if stage in named_turns:
            obstacle_id = named_turns[stage]
            distance, strike_time = check_forward_block(
                model, data, obstacle_id, obstacle_ids, steps, sensors, lidar
            )
            checks.append((stage, obstacle_id, end[:2], distance, strike_time))
    checks = [(stage, model.geom(i).name, xy, d, t, clearances[i])
              for stage, i, xy, d, t in checks]
    if capture:
        np.testing.assert_allclose(np.diff(times), SENSOR_DT, atol=1e-8)
    return Drive(np.array(times), np.array(wheel_samples), np.array(steer_samples),
                 np.array(gyro_samples), np.array(truth), scans, self_hits, ends, checks,
                 np.array(acceleration), np.array(wheel_angles))


def make_route_obstacles(dry_route):
    cylinder, box = mujoco.mjtGeom.mjGEOM_CYLINDER, mujoco.mjtGeom.mjGEOM_BOX
    layout, names = [], {}
    for index, (stage, distance) in enumerate(TURN_OFFSETS.items(), start=1):
        pose = dry_route.ends[stage][1]
        center = pose[:2] + distance * np.array([math.cos(pose[2]), math.sin(pose[2])])
        name = f"test_turn_{index}"
        layout.append((name, center, [0.40, 0.75 + 0.02 * index], cylinder))
        names[stage] = name
    # Distinct side features stabilize registration over the whole route.
    layout.extend([
        ("test_start_left", [-1.40, 1.80], [0.44, 0.80], cylinder),
        ("test_start_right", [0.70, -1.90], [0.62, 0.42, 0.73], box),
        ("test_west_ledge", [1.00, 4.05], [0.49, 0.77, 0.81], box),
        ("test_lower_east", [7.00, 2.15], [0.45, 0.84], cylinder),
        ("test_east_ledge", [9.90, 5.30], [0.44, 0.68, 0.82], box),
        ("test_far_west", [2.00, 7.95], [0.46, 0.75], cylinder),
        ("test_north_west", [5.45, 10.25], [0.68, 0.52, 0.82], box),
        ("test_north", [9.45, 11.85], [0.47, 0.84], cylinder),
        ("test_far_east", [11.40, 9.20], [0.65, 0.39, 0.83], box),
    ])
    return layout, names
