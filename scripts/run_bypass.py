"""Drive the lunar rover to the right of R45 and stop near X=24 m."""

import argparse
from contextlib import nullcontext
import csv
import json
import math
from pathlib import Path
import time

import mujoco
from mujoco import viewer
import numpy as np

from controllers.ackermann import AckermannConverter
from controllers.kinematics import wrap_to_pi
from simulation.scene import load_scene, lunar_scene_id


GOAL_X = 24.0
RIGHT_OFFSET = 2.8
TURN_START_X = 7.0
TURN_LENGTH = 6.0
TEACH_TURN_START_M = 4.375
TEACH_GOAL_DISTANCE_M = 20.625
CONTROL_DT = 0.02
BASELINE = Path(__file__).resolve().parents[1] / "simulation/data/lunar_bypass_baseline.csv"
TRACK_COLUMNS = ("time_s", "x_m", "y_m", "yaw_rad")


def track_sample(data, control) -> tuple[float, float, float, float]:
    x, y = control.xpos[:2]
    return data.time, x, y, math.atan2(control.xmat[3], control.xmat[0])


def draw_segment(scene, start, end, color, width=0.045) -> None:
    if np.linalg.norm(end - start) < 0.001:
        return
    geom = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_CAPSULE,
                        np.zeros(3), np.zeros(3), np.eye(3).ravel(), np.array(color))
    mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, width, start, end)
    scene.ngeom += 1


def draw_baseline(scene, path: Path, map_origin=None) -> None:
    """Draw the saved control-point trajectory as viewer-only geometry."""
    with path.open(newline="", encoding="utf-8") as file:
        points = [np.array([float(row["x_m"]), float(row["y_m"]), 0.035])
                  for row in csv.DictReader(file)]
    if map_origin is not None:
        from sensors.mapping import transform_points

        xy = transform_points([point[:2] for point in points], map_origin)
        points = np.column_stack((xy, np.full(len(xy), 0.035)))
    if len(points) < 2 or len(points) + 1 > scene.maxgeom:
        raise ValueError(f"基准轨迹点数不适合显示：{len(points)}。")

    scene.ngeom = 0
    for start, end in zip(points, points[1:]):
        draw_segment(scene, start, end, [0.12, 0.85, 1.0, 1.0])

    for point, color in ((points[0], [0.20, 1.0, 0.45, 1.0]),
                         (points[-1], [1.0, 0.64, 0.12, 1.0])):
        mujoco.mjv_initGeom(scene.geoms[scene.ngeom], mujoco.mjtGeom.mjGEOM_CYLINDER,
                            np.array([0.24, 0.24, 0.02]), point, np.eye(3).ravel(),
                            np.array(color))
        scene.ngeom += 1


def reference(x: float, start_y: float, turn_start_x: float) -> tuple[float, float, float]:
    """Return reference Y, yaw and curvature along the rightward lane change."""
    u = min(1.0, max(0.0, (x - turn_start_x) / TURN_LENGTH))
    y = start_y - RIGHT_OFFSET * u**3 * (10.0 - 15.0 * u + 6.0 * u**2)
    slope = -RIGHT_OFFSET * 30.0 * u**2 * (1.0 - u)**2 / TURN_LENGTH
    second = -RIGHT_OFFSET * 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u) / TURN_LENGTH**2
    return y, math.atan(slope), second / (1.0 + slope**2)**1.5


def write_track(path, samples) -> None:
    with path.open("x", newline="", encoding="utf-8") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(TRACK_COLUMNS)
        writer.writerows([f"{value:.6f}" for value in sample] for sample in samples)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--viewer", action="store_true", help="Watch the rover drive in real time")
    parser.add_argument("--record", type=Path, help="Save a completed run to a new trajectory CSV")
    parser.add_argument("--teach-dir", type=Path, help="Save the taught trajectory and LiDAR map")
    args = parser.parse_args()
    if args.record and args.record.exists():
        parser.error(f"轨迹文件已存在：{args.record}")
    if args.teach_dir and args.teach_dir.exists():
        parser.error(f"示教目录已存在：{args.teach_dir}")
    model, data = load_scene("lunar")
    rover = data.body("rover")
    control = data.site("control_origin")
    start_y = 0.0 if args.teach_dir else float(control.xpos[1])
    turn_start = TEACH_TURN_START_M if args.teach_dir else TURN_START_X
    goal_x = TEACH_GOAL_DISTANCE_M if args.teach_dir else GOAL_X
    obstacle = model.geom("col_R45").id
    rock_geoms = {geom for geom in range(model.ngeom) if model.geom(geom).name.startswith("col_R")}
    lock_id = model.equality("cargo_lock").id
    drives = [model.actuator(f"drive_{side}_{axle}").id
              for axle in ("front", "middle", "rear") for side in ("left", "right")]
    steering = [model.actuator(f"steer_act_{side}_front").id for side in ("left", "right")]
    converter = AckermannConverter()
    steps = round(CONTROL_DT / model.opt.timestep)
    passed_obstacle = False
    stop_time = None
    samples = []
    if args.teach_dir:
        from sensors.lidar import PlanarLidar
        from sensors.readings import RoverSensors
        from sensors.teaching import TeachingOdometry

        suite = RoverSensors(model)
        lidar = PlanarLidar(model, suite.lidar_site)
        raw_readings, raw_scans, scan_indices = [], [], []

        def observe(scan):
            _, wheel, steer = suite.read_encoders(data)
            accel, gyro = suite.read_imu(data)
            if scan is not None:
                scan_indices.append(len(raw_readings))
                raw_scans.append(scan)
            raw_readings.append((data.time, *wheel, *steer, *accel, *gyro))
            return odometry.observe(data.time, wheel, steer, gyro, scan)

        first_scan = lidar.scan(data)
        odometry = TeachingOdometry(suite, first_scan)
        estimate = observe(first_scan)
        samples.append((data.time, *estimate.pose))
    elif args.record:
        samples.append(track_sample(data, control))

    with viewer.launch_passive(model, data) if args.viewer else nullcontext() as window:
        if window:
            with window.lock():
                window.cam.lookat[:] = (13.5, 9.0, 0.0)
                window.cam.distance = 27.0
                window.cam.azimuth = 90.0
                window.cam.elevation = -65.0
                if not args.teach_dir:
                    draw_baseline(window.user_scn, BASELINE)
        started = time.monotonic()
        tick = 0
        while data.time < 65.0:
            if window and not window.is_running():
                return
            x, y, yaw = estimate.pose if args.teach_dir else track_sample(data, control)[1:]
            ref_y, ref_yaw, curvature = reference(x, start_y, turn_start)
            remaining = goal_x - (x if args.teach_dir else rover.xpos[0])
            speed = min(0.8, max(0.12, remaining))
            if remaining <= 0.03 and stop_time is None:
                stop_time = data.time
            if stop_time is not None:
                speed = 0.0
            omega = speed * (curvature - 1.2 * (y - ref_y) * math.cos(ref_yaw)
                             - 2.5 * math.sin(wrap_to_pi(yaw - ref_yaw)))
            command = converter.convert(speed, omega, dt=CONTROL_DT)

            with window.lock() if window else nullcontext():
                data.ctrl[drives] = command.wheel_speeds
                data.ctrl[steering] = command.steering_angles
                mujoco.mj_step(model, data, nstep=steps)
                mujoco.mj_forward(model, data)
            tick += 1
            if args.teach_dir:
                scan = lidar.scan(data) if tick % 5 == 0 else None
                estimate = observe(scan)
                if scan is not None:
                    samples.append((data.time, *estimate.pose))
                if data.time - odometry.last_match_time >= 1.0:
                    data.ctrl[drives] = 0.0
                    raise RuntimeError("示教连续 1 秒未能匹配历史子图，已停止记录。")
            elif samples and tick % 5 == 0:
                samples.append(track_sample(data, control))
            for contact in data.contact.geom:
                if rock_geoms.intersection(contact):
                    raise RuntimeError(f"车辆碰到岩石，X={rover.xpos[0]:.2f} m。")
            if not data.eq_active[lock_id]:
                raise RuntimeError("行驶过程中货舱锁定约束已释放。")
            if not args.teach_dir and rover.xpos[0] >= data.geom_xpos[obstacle][0]:
                passed_obstacle |= rover.xpos[1] < data.geom_xpos[obstacle][1] - 2.0
            if window:
                window.sync()
                time.sleep(max(0.0, started + data.time - time.monotonic()))
            if stop_time is not None and data.time - stop_time >= 1.0:
                break

        if args.teach_dir:
            x, y, yaw = estimate.pose
            stopped = abs(estimate.forward_speed_m_s) < 0.02
            arrived = abs(x - goal_x) <= 0.15
        else:
            x, y = rover.xpos[:2]
            yaw = math.atan2(rover.xmat[3], rover.xmat[0])
            stopped = np.linalg.norm(data.joint("rover_pose").qvel[:2]) <= 0.02
            arrived = passed_obstacle and abs(x - goal_x) <= 0.15
        if not arrived or not stopped or abs(y - (start_y - RIGHT_OFFSET)) > 0.15 or abs(yaw) > math.radians(3):
            raise RuntimeError(f"绕行未达到目标，停车位姿为 ({x:.2f}, {y:.2f}, {math.degrees(yaw):.2f}°)。")
        print(f"绕行结束。停车 X={x:.2f} m，Y={y:.2f} m，航向 {math.degrees(yaw):.2f}°。")
        if samples:
            if data.time > samples[-1][0]:
                samples.append((data.time, *estimate.pose) if args.teach_dir else track_sample(data, control))
        if args.teach_dir:
            args.teach_dir.mkdir(parents=True)
            write_track(args.teach_dir / "trajectory.csv", samples)
            odometry.mapper.save(args.teach_dir / "reference_map.npy")
            np.savez_compressed(
                args.teach_dir / "sensor_log.npz",
                readings=np.asarray(raw_readings),
                lidar_reading_indices=np.asarray(scan_indices),
                lidar_offsets=np.r_[0, np.cumsum([len(scan) for scan in raw_scans])],
                lidar_xy=np.concatenate(raw_scans),
            )
            metadata = {
                "scene_id": lunar_scene_id(),
                "pose_source": "lidar_wheel_imu",
                "initial_pose": samples[0][1:],
                "goal_pose": samples[-1][1:],
                "turn_start_x_m": turn_start,
                "accepted_scans": odometry.accepted_scans,
            }
            (args.teach_dir / "metadata.json").write_text(json.dumps(metadata, indent=2), encoding="utf-8")
            print(f"已保存示教轨迹与雷达地图：{args.teach_dir}")
        if args.record:
            args.record.parent.mkdir(parents=True, exist_ok=True)
            write_track(args.record, samples)
            print(f"已保存轨迹：{args.record}")
        while window and window.is_running():
            window.sync()
            time.sleep(0.05)


if __name__ == "__main__":
    main()
