"""Run independent, deterministic MPC tracking experiments without MuJoCo."""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

from controllers.ackermann import AckermannConverter
from controllers.kinematics import UnicycleKinematics, VehicleParams
from controllers.mpc import MPCController
from controllers.reference_path import PathTracker, ReferencePath


def run_case(path, lateral, heading_deg, *, disturbance=False):
    vehicle = VehicleParams()
    model = UnicycleKinematics(vehicle)
    converter = AckermannConverter(vehicle)
    controller = MPCController(vehicle)
    tracker = PathTracker(path)
    dt = controller.config.dt
    pose = np.array([0.0, lateral, math.radians(heading_deg)])
    last_command = (0.0, 0.0)
    yaw_rate = 0.0
    disturbance_time = 4.0 if disturbance else 0.0
    disturbed = False
    aligned_for = 0.0
    recovered_at = None
    rows = []
    for step in range(round(60 / dt)):
        now = step * dt
        if disturbance and not disturbed and now >= disturbance_time:
            pose[1] += 0.5
            pose[2] += math.radians(15)
            disturbed = True
        info = tracker.update(pose[:2], pose[2])
        if info["done"]:
            break
        result = controller.compute(pose, path, info["s"], 0.8, last_command, yaw_rate=yaw_rate)
        command = converter.convert(result.v, result.omega, dt=dt)
        last_command = result.v, result.omega
        actual_speed, yaw_rate = converter.inverse(command.wheel_speeds, command.steering_angles)
        rows.append((now, *pose, info["e_y"], math.degrees(info["e_psi"]), actual_speed, yaw_rate,
                     *command.steering_angles, *command.wheel_speeds, result.solve_ms, result.status))
        if now >= disturbance_time and abs(info["e_y"]) <= 0.10 and abs(info["e_psi"]) <= math.radians(5):
            aligned_for += dt
            if recovered_at is None and aligned_for >= 1.0 - 1e-8:
                recovered_at = now - disturbance_time
        else:
            aligned_for = 0.0
        pose = model.step_arc(pose, (actual_speed, yaw_rate), dt)

    failures = sum(row[-1] != "solved" for row in rows)
    settle_after = disturbance_time + recovered_at if recovered_at is not None else math.inf
    settled = [row for row in rows if row[0] >= settle_after]
    lateral_max = max((abs(row[4]) for row in settled), default=None)
    heading_max = max((abs(row[5]) for row in settled), default=None)
    max_solve_ms = max(row[-2] for row in rows)
    return rows, {
        "success": (info["done"] and failures == 0 and recovered_at is not None
                    and recovered_at < 10 and lateral_max <= 0.10 and heading_max <= 5.0),
        "recovery_s": recovered_at,
        "settled_max_lateral_m": lateral_max,
        "settled_max_heading_deg": heading_max,
        "solver_failures": failures,
        "max_solve_ms": max_solve_ms,
    }


def plot_case(path, rows, output):
    from matplotlib import pyplot as plt

    data = np.asarray([row[:-1] for row in rows])
    time = data[:, 0]
    figure, axes = plt.subplots(3, 3, figsize=(13, 9), layout="constrained")
    plots = axes.ravel()
    plots[0].plot(*path.points[:, :2].T, "--", label="Reference")
    plots[0].plot(data[:, 1], data[:, 2], label="Actual")
    plots[0].set(xlabel="X (m)", ylabel="Y (m)", aspect="equal")
    plots[0].legend()
    for ax, columns, label in zip(
        plots[1:], [4, 5, 6, 7, slice(8, 10), slice(10, 16), -1],
        ["Lateral error (m)", "Heading error (deg)", "Speed (m/s)", "Yaw rate (rad/s)",
         "Front steer (rad)", "Wheel speed (rad/s)", "Solve time (ms)"],
    ):
        ax.plot(time, data[:, columns])
        ax.set(xlabel="Time (s)", ylabel=label)
    plots[-1].set_visible(False)
    figure.savefig(output, dpi=150)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--plot", action="store_true")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    straight = ReferencePath.straight(length=14)
    cases = {
        "straight": (straight, 0.0, 0.0),
        "arc": (ReferencePath.circular_arc(sweep_deg=120), 0.0, 0.0),
        "s_curve": (ReferencePath.s_curve(), 0.0, 0.0),
        "lateral_left": (straight, 0.5, 0.0),
        "lateral_right": (straight, -0.5, 0.0),
        "heading": (straight, 0.0, 15.0),
        "combined": (straight, 0.5, 15.0),
        "in_motion": (straight, 0.0, 0.0),
    }
    summary = {}
    for name, (path, lateral, heading) in cases.items():
        rows, summary[name] = run_case(path, lateral, heading, disturbance=name == "in_motion")
        with (args.out / f"{name}.csv").open("w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file, lineterminator="\n")
            writer.writerow(("time_s", "x_m", "y_m", "yaw_rad", "lateral_m", "heading_deg",
                             "v_m_s", "omega_rad_s", "steer_fl_rad", "steer_fr_rad",
                             *(f"wheel_{wheel.lower()}_rad_s" for wheel in VehicleParams().wheel_order),
                             "solve_ms", "status"))
            writer.writerows(rows)
        if args.plot:
            plot_case(path, rows, args.out / f"{name}.png")
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0 if all(case["success"] for case in summary.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
