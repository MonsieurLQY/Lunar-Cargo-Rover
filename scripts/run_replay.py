"""Replay a taught lunar trajectory with live LiDAR, IMU and encoder positioning."""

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
from controllers.reference_path import PathTracker, ReferencePath
from scripts.run_bypass import draw_baseline, draw_segment, track_sample
from sensors.lidar import PlanarLidar
from sensors.localization import Localization
from sensors.mapping import PointCloudMapper
from sensors.readings import RoverSensors
from simulation.scene import load_scene, lunar_scene_id


CONTROL_DT = 0.01
SCAN_TICKS = 10
LOG_COLUMNS = (
    "time_s", "actual_x_m", "actual_y_m", "actual_yaw_rad",
    "estimated_x_m", "estimated_y_m", "estimated_yaw_rad",
    "actual_cross_track_m", "estimated_cross_track_m", "actual_heading_error_rad",
    "lidar_accepted", "lidar_status", "lidar_rmse_m", "lidar_inlier_ratio",
)


def taught_path(trajectory: Path) -> tuple[ReferencePath, np.ndarray]:
    samples = np.loadtxt(trajectory, delimiter=",", skiprows=1, usecols=(1, 2, 3), ndmin=2)
    if len(samples) < 3 or not np.isfinite(samples).all():
        raise ValueError("示教轨迹至少需要三个有效位姿。")

    # Drop repeated stationary samples before interpolation by distance.
    distance = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(samples[:, :2], axis=0), axis=1))]
    moving = np.r_[True, np.diff(distance) > 1e-6]
    if distance[-1] < 0.1:
        raise ValueError("示教轨迹没有足够的行驶距离。")
    grid = np.linspace(0.0, distance[-1], math.ceil(distance[-1] / 0.05) + 1)
    xy = [np.interp(grid, distance[moving], axis[moving]) for axis in samples[:, :2].T]
    yaw = np.interp(grid, distance[moving], np.unwrap(samples[:, 2])[moving])
    path = ReferencePath(np.column_stack((*xy, yaw)))
    # Average the recorded heading change over a short arc to reduce sample noise.
    left, right = np.maximum(0.0, grid - 0.25), np.minimum(grid[-1], grid + 0.25)
    curvature = (np.interp(right, grid, yaw) - np.interp(left, grid, yaw)) / (right - left)
    return path, curvature


def run_replay(teach_dir: Path, shift_y: float, output_dir: Path, show_viewer: bool = False) -> dict:
    trajectory = teach_dir / "trajectory.csv"
    metadata = json.loads((teach_dir / "metadata.json").read_text(encoding="utf-8"))
    if metadata["scene_id"] != lunar_scene_id():
        raise ValueError("当前月面场景与示教场景不一致，请重新示教。")
    nominal = np.asarray(metadata["initial_pose"])
    goal = np.asarray(metadata["goal_pose"])
    path, curvature = taught_path(trajectory)

    model, data = load_scene("lunar")
    for joint in ("rover_pose", "cargo_pose"):
        data.joint(joint).qpos[1] += shift_y
    mujoco.mj_forward(model, data)

    suite = RoverSensors(model)
    lidar = PlanarLidar(model, suite.lidar_site)
    localizer = Localization(suite, PointCloudMapper.load(teach_dir / "reference_map.npy"), nominal)
    tracker = PathTracker(path)
    truth_tracker = PathTracker(path)
    converter = AckermannConverter()
    control = data.site(suite.control_site)
    drives = [model.actuator(f"drive_{side}_{axle}").id
              for axle in ("front", "middle", "rear") for side in ("left", "right")]
    steering = [model.actuator(f"steer_act_{side}_front").id for side in ("left", "right")]
    rocks = {index for index in range(model.ngeom) if model.geom(index).name.startswith("col_R")}
    lock_id = model.equality("cargo_lock").id
    steps = round(CONTROL_DT / model.opt.timestep)
    if not math.isclose(steps * model.opt.timestep, CONTROL_DT):
        raise ValueError("物理步长必须整除定位周期。")

    output_dir.mkdir(parents=True)
    records = []
    last_accepted = None
    initial_estimate = None
    estimated_speed = None
    recovered_at = None
    aligned_since = None
    brake_time = None
    reason = "timeout"
    collision = False
    locked = bool(data.eq_active[lock_id])
    previous_point = None
    with viewer.launch_passive(model, data) if show_viewer else nullcontext() as window:
        if window:
            with window.lock():
                window.cam.lookat[:] = (13.5, 9.0, 0.0)
                window.cam.distance = 27.0
                window.cam.azimuth = 90.0
                window.cam.elevation = -65.0
                draw_baseline(window.user_scn, trajectory)
        started = time.monotonic()
        for tick in range(round(65.0 / CONTROL_DT) + 1):
            if window and not window.is_running():
                reason = "viewer_closed"
                break
            now = data.time
            _, wheel, steer = suite.read_encoders(data)
            _, gyro = suite.read_imu(data)
            localizer.predict(now, wheel, steer, gyro)
            diagnostics = None
            if tick % SCAN_TICKS == 0:
                diagnostics = localizer.update_lidar(now, lidar.scan(data))
                if diagnostics["accepted"]:
                    last_accepted = now
            estimate = localizer.get_estimate()
            estimated_speed = abs(estimate.forward_speed_m_s)
            tracking = tracker.update(estimate.pose[:2], estimate.pose[2])
            actual = track_sample(data, control)[1:]
            evidence = truth_tracker.update(actual[:2], actual[2])
            if recovered_at is None and actual[0] < metadata["turn_start_x_m"]:
                if abs(evidence["e_y"]) <= 0.10 and abs(evidence["e_psi"]) <= math.radians(5):
                    if aligned_since is None:
                        aligned_since = now
                    if now - aligned_since >= 1.0 - 1e-8:
                        recovered_at = now
                else:
                    aligned_since = None

            if diagnostics is not None:
                records.append((now, *actual, *estimate.pose, evidence["e_y"], tracking["e_y"],
                                evidence["e_psi"], diagnostics["accepted"],
                                diagnostics["reason"], diagnostics["rmse"],
                                diagnostics["inlier_ratio"]))
                if window:
                    point = np.array([actual[0], actual[1], 0.08])
                    with window.lock():
                        if previous_point is not None and window.user_scn.ngeom < window.user_scn.maxgeom:
                            draw_segment(window.user_scn, previous_point, point, [1.0, 0.45, 0.15, 1.0], 0.025)
                    previous_point = point

            if tick == 0:
                initial_estimate = estimate.pose
                if last_accepted is None:
                    reason = "initial_localization_rejected"
                    break

            collision |= any(rocks.intersection(contact) for contact in data.contact.geom)
            locked &= bool(data.eq_active[lock_id])
            remaining = path.length - tracking["s"]
            if brake_time is None:
                if collision or not locked:
                    reason = "rock_contact" if collision else "cargo_unlocked"
                elif now - last_accepted >= 1.0 - 1e-8:
                    reason = "localization_lost"
                elif remaining <= 0.04:
                    reason = "goal"
                if reason != "timeout":
                    brake_time = now
            if brake_time is not None and now - brake_time >= 1.0 - 1e-8:
                break

            speed = 0.0 if brake_time is not None else min(0.8, max(0.12, remaining))
            kappa = np.interp(tracking["s"], path.s, curvature)
            omega = speed * (kappa - 1.2 * tracking["e_y"] - 2.5 * math.sin(tracking["e_psi"]))
            command = converter.convert(speed, omega, dt=CONTROL_DT)
            with window.lock() if window else nullcontext():
                data.ctrl[drives] = command.wheel_speeds
                data.ctrl[steering] = command.steering_angles
                mujoco.mj_step(model, data, nstep=steps)
                mujoco.mj_forward(model, data)
            if window:
                window.sync()
                time.sleep(max(0.0, started + data.time - time.monotonic()))

        # Stop commands and evaluate against simulation truth, separate from the controller.
        with window.lock() if window else nullcontext():
            data.ctrl[drives] = 0.0
        actual = np.asarray(track_sample(data, control)[1:])
        position_error = float(np.linalg.norm(actual[:2] - goal[:2]))
        heading_error = abs(math.degrees(wrap_to_pi(actual[2] - goal[2])))
        speed = float(np.linalg.norm(data.joint("rover_pose").qvel[:2]))
        success = (reason == "goal" and recovered_at is not None and not collision and locked
                   and position_error <= 0.20 and heading_error <= 5.0 and speed < 0.02
                   and estimated_speed is not None and estimated_speed < 0.02)
        report = {
            "success": success, "reason": reason, "shift_y_m": shift_y,
            "initial_estimated_pose": initial_estimate, "recovered_at_s": recovered_at,
            "stop_pose": actual.tolist(), "stop_position_error_m": position_error,
            "stop_heading_error_deg": heading_error, "stop_speed_m_s": speed,
            "estimated_stop_speed_m_s": estimated_speed,
            "brake_time_s": brake_time,
            "rock_contact": collision, "cargo_locked": locked, "duration_s": data.time,
        }
        with (output_dir / "replay.csv").open("w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file, lineterminator="\n")
            writer.writerow(LOG_COLUMNS)
            writer.writerows(records)
        (output_dir / "summary.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(json.dumps(report, ensure_ascii=False))
        while window and window.is_running():
            window.sync()
            time.sleep(0.05)
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--teach-dir", type=Path, required=True)
    parser.add_argument("--shift-y", type=float, default=0.0)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--viewer", action="store_true")
    args = parser.parse_args()
    if not math.isfinite(args.shift_y):
        parser.error("--shift-y 需要为有限数值。")
    output = args.out or Path("outputs") / time.strftime("lunar-replay-%Y%m%d-%H%M%S")
    if output.exists():
        parser.error(f"复驶输出目录已存在：{output}")
    report = run_replay(args.teach_dir, args.shift_y, output, args.viewer)
    raise SystemExit(0 if report["success"] else 1)


if __name__ == "__main__":
    main()
