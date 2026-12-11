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
from controllers.mpc import MPCController
from controllers.reference_path import PathTracker, ReferencePath
from scripts.run_bypass import draw_baseline, draw_segment, track_sample
from sensors.lidar import PlanarLidar
from sensors.localization import Localization
from sensors.mapping import PointCloudMapper
from sensors.readings import RoverSensors
from simulation.scene import load_scene, lunar_scene_id
from simulation.unload import unload_cargo


CONTROL_DT = 0.01
SCAN_TICKS = 10
INITIAL_DISPLAY_S = 4.0
DELIVERY_INITIAL_DISPLAY_S = 2.0
VIEWER_PLAYBACK_RATE = 1.15
LOG_COLUMNS = (
    "time_s", "actual_x_m", "actual_y_m", "actual_yaw_rad",
    "estimated_x_m", "estimated_y_m", "estimated_yaw_rad",
    "actual_cross_track_m", "estimated_cross_track_m", "actual_heading_error_rad",
    "lidar_accepted", "lidar_status", "lidar_rmse_m", "lidar_inlier_ratio",
)


def show_correction(window, actual, predicted, corrected, target_yaw, diagnostics, omega, now):
    """Display estimator and controller values without changing simulation state."""
    lidar_delta = np.array(corrected[:2]) - predicted[:2]
    with window.lock():
        # Pull back after the initial correction so R45 and the route stay visible.
        blend = min(1.0, max(0.0, (now - 6.0) / 3.0))
        window.cam.lookat[:] = (1.0 - blend) * np.array([actual[0] + 0.7, actual[1], 0.4]) + blend * np.array([13.5, 9.0, 0.0])
        window.cam.distance = (1.0 - blend) * 5.5 + blend * 27.0
    yaw_delta = math.degrees(wrap_to_pi(corrected[2] - predicted[2]))
    correction = (f"dX {lidar_delta[0]:+.3f} m, dY {lidar_delta[1]:+.3f} m, yaw {yaw_delta:+.1f} deg"
                  if diagnostics["accepted"] else diagnostics["reason"])
    window.set_texts((
        mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
        "Sim time\nLiDAR correction\nVehicle heading\nRoute tangent\nYaw-rate command\nRoute / replay",
        f"{now:.1f} s\n{correction}\n{math.degrees(actual[2]):+.1f} deg"
        f"\n{math.degrees(target_yaw):+.1f} deg\n{math.degrees(omega):+.1f} deg/s\nCyan / orange",
    ))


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
    # Smooth sensor position jitter before taking tangents. Odd reflection
    # preserves the recorded endpoints while filtering the interior.
    radius = min(5, len(grid) - 1)
    weights = np.ones(2 * radius + 1) / (2 * radius + 1)
    xy = [np.convolve(np.pad(axis, radius, mode="reflect", reflect_type="odd"), weights, mode="valid")
          for axis in xy]
    yaw = np.interp(grid, distance[moving], np.unwrap(samples[:, 2])[moving])
    path = ReferencePath(np.column_stack((*xy, yaw)))
    # Average the recorded heading change over a short arc to reduce sample noise.
    left, right = np.maximum(0.0, grid - 0.40), np.minimum(grid[-1], grid + 0.40)
    curvature = (np.interp(right, grid, yaw) - np.interp(left, grid, yaw)) / (right - left)
    return path, curvature


def perturb_start(model, data, shift_y: float, shift_yaw_deg: float) -> None:
    center = data.site("control_origin").xpos[:2].copy()
    angle = math.radians(shift_yaw_deg)
    sin_yaw, cos_yaw = math.sin(angle), math.cos(angle)
    rotation = np.array([[cos_yaw, -sin_yaw], [sin_yaw, cos_yaw]])
    orientation = np.array([math.cos(angle / 2), 0.0, 0.0, math.sin(angle / 2)])
    for joint in ("rover_pose", "cargo_pose"):
        qpos = data.joint(joint).qpos
        qpos[:2] = center + rotation @ (qpos[:2] - center) + [0.0, shift_y]
        mujoco.mju_mulQuat(qpos[3:7], orientation, qpos[3:7].copy())
    mujoco.mj_forward(model, data)


def run_replay(teach_dir: Path, shift_y: float, output_dir: Path, show_viewer: bool = False,
               *, shift_yaw_deg: float = 0.0, unload: bool = False,
               controller: str = "mpc") -> dict:
    trajectory = teach_dir / "trajectory.csv"
    metadata = json.loads((teach_dir / "metadata.json").read_text(encoding="utf-8"))
    if metadata["scene_id"] != lunar_scene_id():
        raise ValueError("当前月面场景与示教场景不一致，请重新示教。")
    if metadata.get("pose_source") != "lidar_wheel_imu":
        raise ValueError("该目录使用旧版真值示教，请用 --teach-dir 重新采集传感器示教数据。")
    nominal = np.asarray(metadata["initial_pose"])
    goal = np.asarray(metadata["goal_pose"])
    path, curvature = taught_path(trajectory)

    model, data = load_scene("lunar")
    # This transform is only for drawing overlays and evaluating ground truth.
    visual_origin = np.asarray(track_sample(data, data.site("control_origin"))[1:])
    cos_yaw, sin_yaw = math.cos(visual_origin[2]), math.sin(visual_origin[2])
    world_to_map = np.array([[cos_yaw, sin_yaw], [-sin_yaw, cos_yaw]])

    def evaluation_pose(actual):
        x, y = world_to_map @ (actual[:2] - visual_origin[:2])
        return x, y, wrap_to_pi(actual[2] - visual_origin[2])

    perturb_start(model, data, shift_y, shift_yaw_deg)

    suite = RoverSensors(model)
    lidar = PlanarLidar(model, suite.lidar_site)
    localizer = Localization(suite, PointCloudMapper.load(teach_dir / "reference_map.npy"), nominal)
    tracker = PathTracker(path)
    truth_tracker = PathTracker(path)
    converter = AckermannConverter()
    mpc = MPCController(converter.p) if controller == "mpc" else None
    if mpc:
        mpc_ticks = round(mpc.config.dt / CONTROL_DT)
        if mpc_ticks < 1 or not math.isclose(mpc_ticks * CONTROL_DT, mpc.config.dt):
            raise ValueError("定位周期必须整除 MPC 控制周期。")
    elif controller != "feedback":
        raise ValueError(f"未知控制器：{controller}")
    mpc_records = []
    mpc_failures = 0
    held_control = (0.0, 0.0)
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
    with (viewer.launch_passive(model, data, show_left_ui=False, show_right_ui=False)
          if show_viewer else nullcontext()) as window:
        playback_start = time.monotonic()
        if window:
            with window.lock():
                window.cam.lookat[:] = (13.5, 9.0, 0.0)
                window.cam.distance = 27.0
                window.cam.azimuth = 90.0
                window.cam.elevation = -65.0
                draw_baseline(window.user_scn, trajectory, visual_origin)
        started = time.monotonic()
        for tick in range(round(65.0 / CONTROL_DT) + 1):
            if window and not window.is_running():
                reason = "viewer_closed"
                break
            now = data.time
            _, wheel, steer = suite.read_encoders(data)
            _, gyro = suite.read_imu(data)
            predicted = localizer.predict(now, wheel, steer, gyro)
            diagnostics = None
            if tick % SCAN_TICKS == 0:
                diagnostics = localizer.update_lidar(now, lidar.scan(data), startup_search=tick == 0)
                if diagnostics["accepted"]:
                    last_accepted = now
            estimate = localizer.get_estimate()
            estimated_speed = abs(estimate.forward_speed_m_s)
            tracking = tracker.update(estimate.pose[:2], estimate.pose[2])
            actual_world = track_sample(data, control)[1:]
            actual = evaluation_pose(actual_world)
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
                    point = np.array([actual_world[0], actual_world[1], 0.08])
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

            if brake_time is not None:
                speed, omega = 0.0, 0.0
            elif mpc:
                if tick % mpc_ticks == 0:
                    result = mpc.compute(
                        estimate.pose, path, tracking["s"], 0.8, held_control,
                        yaw_rate=estimate.yaw_rate_rad_s,
                    )
                    held_control = (result.v, result.omega)
                    mpc_records.append((now, result.status, result.solve_ms, result.iterations,
                                        result.v, result.omega))
                    mpc_failures = 0 if result.status == "solved" else mpc_failures + 1
                    if mpc_failures >= 3:
                        reason, brake_time = "mpc_failed", now
                speed, omega = held_control
            else:
                speed = min(0.8, max(0.12, remaining))
                kappa = np.interp(tracking["s"], path.s, curvature)
                omega = speed * (kappa - 1.6 * tracking["e_y"] - 2.5 * math.sin(tracking["e_psi"]))
            command = converter.convert(speed, omega, dt=CONTROL_DT)
            if window and diagnostics is not None:
                target_yaw = wrap_to_pi(tracking["psi_ref"] + visual_origin[2])
                show_correction(window, actual_world, predicted.pose, estimate.pose,
                                target_yaw, diagnostics, command.omega, now)
                if tick == 0:
                    window.sync()
                    time.sleep(DELIVERY_INITIAL_DISPLAY_S if unload else INITIAL_DISPLAY_S)
                    started = time.monotonic()
                    if not window.is_running():
                        reason = "viewer_closed"
                        break
            with window.lock() if window else nullcontext():
                data.ctrl[drives] = command.wheel_speeds
                data.ctrl[steering] = command.steering_angles
                mujoco.mj_step(model, data, nstep=steps)
                mujoco.mj_forward(model, data)
            if window:
                if tick % 5 == 0:
                    window.sync()
                elapsed = data.time / VIEWER_PLAYBACK_RATE
                time.sleep(max(0.0, started + elapsed - time.monotonic()))

        # Stop commands and evaluate against simulation truth, separate from the controller.
        with window.lock() if window else nullcontext():
            data.ctrl[drives] = 0.0
        actual = np.asarray(evaluation_pose(track_sample(data, control)[1:]))
        position_error = float(np.linalg.norm(actual[:2] - goal[:2]))
        heading_error = abs(math.degrees(wrap_to_pi(actual[2] - goal[2])))
        speed = float(np.linalg.norm(data.joint("rover_pose").qvel[:2]))
        estimated_goal_error = float(np.linalg.norm(np.asarray(estimate.pose[:2]) - goal[:2])) if records else None
        arrived = (reason == "goal" and not collision and locked and estimated_speed is not None
                   and estimated_speed < 0.02 and estimated_goal_error is not None
                   and estimated_goal_error <= 0.20)
        success = (arrived and recovered_at is not None and position_error <= 0.20
                   and heading_error <= 5.0 and speed < 0.02)
        report = {
            "success": success, "reason": reason, "controller": controller, "shift_y_m": shift_y,
            "shift_yaw_deg": shift_yaw_deg,
            "initial_estimated_pose": initial_estimate, "recovered_at_s": recovered_at,
            "stop_pose": actual.tolist(), "stop_position_error_m": position_error,
            "estimated_goal_error_m": estimated_goal_error,
            "stop_heading_error_deg": heading_error, "stop_speed_m_s": speed,
            "estimated_stop_speed_m_s": estimated_speed,
            "brake_time_s": brake_time,
            "rock_contact": collision, "cargo_locked": locked, "duration_s": data.time,
        }
        if mpc:
            solve_times = [row[2] for row in mpc_records]
            report["mpc"] = {
                "solves": len(mpc_records),
                "failures": sum(row[1] != "solved" for row in mpc_records),
                "median_solve_ms": float(np.median(solve_times)) if solve_times else None,
                "max_solve_ms": max(solve_times, default=None),
            }
            with (output_dir / "mpc.csv").open("w", newline="", encoding="utf-8") as file:
                writer = csv.writer(file, lineterminator="\n")
                writer.writerow(("time_s", "status", "solve_ms", "iterations", "v_m_s", "omega_rad_s"))
                writer.writerows(mpc_records)
        with (output_dir / "replay.csv").open("w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file, lineterminator="\n")
            writer.writerow(LOG_COLUMNS)
            writer.writerows(records)
        if unload:
            delivery = unload_cargo(model, data, window, playback_rate=VIEWER_PLAYBACK_RATE) if arrived else {
                "success": False, "reason": "estimated_goal_not_reached",
            }
            report["unload"] = delivery
            report["success"] = success and delivery["success"]
            if window:
                report["playback_elapsed_s"] = time.monotonic() - playback_start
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
    parser.add_argument("--shift-yaw-deg", type=float, default=0.0,
                        help="Initial heading offset in degrees, positive from +X toward +Y")
    parser.add_argument("--out", type=Path)
    parser.add_argument("--controller", choices=("mpc", "feedback"), default="mpc")
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--unload", action="store_true", help="Unload the cargo and drive clear after parking")
    args = parser.parse_args()
    if not math.isfinite(args.shift_y) or not math.isfinite(args.shift_yaw_deg):
        parser.error("--shift-y 和 --shift-yaw-deg 需要为有限数值。")
    output = args.out or Path("outputs") / time.strftime("lunar-replay-%Y%m%d-%H%M%S")
    if output.exists():
        parser.error(f"复驶输出目录已存在：{output}")
    report = run_replay(args.teach_dir, args.shift_y, output, args.viewer,
                        shift_yaw_deg=args.shift_yaw_deg, unload=args.unload, controller=args.controller)
    raise SystemExit(0 if report["success"] else 1)


if __name__ == "__main__":
    main()
