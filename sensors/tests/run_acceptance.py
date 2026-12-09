"""Run formal-rover sensor, mapping, ICP, and localization acceptance tests."""

import argparse
from collections import Counter
import csv
import json
from pathlib import Path

import mujoco
import numpy as np

from sensors.tests.test_icp import test_icp
from sensors.lidar import PlanarLidar
from sensors.localization import Localization
from sensors.mapping import PointCloudMapper, transform_points
from sensors.odometry import Odometry, wrap_angle
from sensors.readings import RoverSensors
from sensors.tests.formal_route import (
    SCAN_EVERY, SENSOR_DT, collect, make_route_obstacles, model_for_scene,
)

INITIAL_ERROR = np.array([-0.18, 0.15, np.deg2rad(3)])


def validate_interfaces():
    box = mujoco.mjtGeom.mjGEOM_BOX
    model = model_for_scene([
        ("test_high", (3.00, 0.0), [0.30, 0.48, 0.65], box),
        ("test_low", (2.18, -1.50), [0.23, 0.23, 0.40], box),
        ("test_display", (1.70, 0.0), [0.05, 0.20, 0.70], box),
        ("test_far", (0.68, 12.0), [0.20, 0.20, 0.70], box),
    ])
    model.geom_group[model.geom("test_display").id] = 5
    data = mujoco.MjData(model)
    suite = RoverSensors(model)
    lidar = PlanarLidar(model, suite.lidar_site)
    mujoco.mj_forward(model, data)
    np.testing.assert_allclose(data.site(suite.lidar_site).xpos, [0.680, 0.0, 1.125])
    ranges, self_hits = lidar.scan_ranges(data)
    assert not self_hits.any() and np.isnan(ranges[315]) and np.isnan(ranges[90])
    np.testing.assert_allclose(ranges[0], 2.02, atol=1e-7)
    # Move only the virtual scanner for a controlled observation of the low box.
    lidar_height = model.site(suite.lidar_site).pos[2]
    model.site(suite.lidar_site).pos[:] = [1.0, 0, 0.38]
    mujoco.mj_forward(model, data)
    site = data.site(suite.lidar_site)
    ray = np.ascontiguousarray(
        (np.array([2.18, -1.50, site.xpos[2]]) - site.xpos)
        / np.linalg.norm([2.18 - site.xpos[0], -1.50 - site.xpos[1]])
    )
    geom = np.empty(1, dtype=np.int32)
    assert mujoco.mj_ray(model, data, site.xpos, ray, None, True, -1, geom) > 0
    assert geom[0] == model.geom("test_low").id
    model.site(suite.lidar_site).pos[:] = [1.10, 0, 0.15]
    mujoco.mj_forward(model, data)
    masked_ranges, masked_hits = lidar.scan_ranges(data)
    assert masked_hits[180] and np.isnan(masked_ranges[180])
    model.site(suite.lidar_site).pos[:] = [0.680, 0, lidar_height]
    mujoco.mj_step(model, data, nstep=500)
    mujoco.mj_forward(model, data)
    acc, gyro = suite.read_imu(data)
    np.testing.assert_allclose(acc, [0, 0, 1.62], atol=0.02)
    np.testing.assert_allclose(gyro, 0, atol=0.002)
    _, wheel, steer = suite.read_encoders(data)
    np.testing.assert_allclose(wheel, np.zeros(6), atol=0.002)
    np.testing.assert_allclose(steer, np.zeros(2), atol=0.002)
    return lidar.scan(data), float(acc[2]), float(ranges[0])


def verify_icp_and_wheel_math(suite):
    estimator = Odometry(suite.radius_m, suite.wheels_in_base, suite.initial_pose)
    np.testing.assert_allclose(
        estimator.forward_speed(np.ones(6) * 2, np.zeros(2), 0), 2 * suite.radius_m
    )
    x, y = suite.wheels_in_base.T
    yaw_rate, forward = 0.17, 0.63
    steer = np.r_[np.arctan2(yaw_rate * x[:2], forward - yaw_rate * y[:2]), np.zeros(4)]
    wheels = ((forward - yaw_rate * y) * np.cos(steer)
              + yaw_rate * x * np.sin(steer)) / suite.radius_m
    np.testing.assert_allclose(estimator.forward_speed(wheels, steer[:2], yaw_rate), forward)

    test_icp(suite.lidar_in_base)


def localize(suite, reference, replay):
    initial = suite.initial_pose + INITIAL_ERROR
    localization = Localization(suite, reference, initial)
    wheel_only = Odometry(suite.radius_m, suite.wheels_in_base, initial)
    faults = {}
    for stage, kind, count in (("straight_1", "rejected", 12), ("straight_2", "missing", 8)):
        start_slot = round((replay.ends[stage][0] + 1.4) / (SENSOR_DT * SCAN_EVERY))
        faults[kind] = range(start_slot * SCAN_EVERY,
                             (start_slot + count) * SCAN_EVERY, SCAN_EVERY)
    rejected = set(faults["rejected"])
    missing = set(faults["missing"])
    full, baseline, events = [], [], {}
    for i, (time, wheel, steer, gyro) in enumerate(
        zip(replay.times, replay.wheels, replay.steer, replay.gyro)
    ):
        prior = localization.predict(time, wheel, steer, gyro)
        if i:
            wheel_only.update((wheel + replay.wheels[i - 1]) / 2,
                              (steer + replay.steer[i - 1]) / 2,
                              (gyro + replay.gyro[i - 1]) / 2, time - replay.times[i - 1])
        if i in replay.scans:
            scan = replay.scans[i]
            if i in missing:
                status, info = "missing", {"reason": "injected_dropout"}
            else:
                if i in rejected:
                    scan = scan + [30, 0]
                info = localization.update_lidar(time, scan)
                status = "accepted" if info["accepted"] else "rejected"
            posterior = localization.get_estimate()
            if status != "accepted":
                assert posterior == prior
            events[i] = (status, info, prior.pose)
        full.append(localization.get_estimate())
        baseline.append(wheel_only.pose)
    return full, np.array(baseline), events, faults


def assess(replay, full, baseline, events, faults):
    estimated = np.array([item.pose for item in full])
    position_error = np.linalg.norm(estimated[:, :2] - replay.truth[:, :2], axis=1)
    odometry_error = np.linalg.norm(baseline[:, :2] - replay.truth[:, :2], axis=1)
    heading_error = np.rad2deg(wrap_angle(estimated[:, 2] - replay.truth[:, 2]))
    odometry_heading = np.rad2deg(wrap_angle(baseline[:, 2] - replay.truth[:, 2]))
    counts = Counter(status for status, _, _ in events.values())
    for kind, ticks in faults.items():
        assert all(events[index][0] == kind for index in ticks)
    assert counts["accepted"] / (len(events) - 20) >= 0.95
    assert np.mean(position_error ** 2) < np.mean(odometry_error ** 2)
    assert len(estimated) == len(replay.times)
    for name, target in (("left_90", 90.0), ("right_60", -60.0), ("left_45", 45.0)):
        np.testing.assert_allclose(replay.ends[name][2], target, atol=1.0)
        end = int(round(replay.ends[name][0] / SENSOR_DT))
        assert np.all(np.sign(target) * replay.steer[end - 20:end].mean(axis=0) > 0.1)
        assert np.sign(target) * replay.gyro[end - 20:end, 2].mean() > 0.1

    fault_metrics = {}
    for kind, ticks in faults.items():
        first_good = ticks.stop
        assert events[first_good][0] == "accepted"
        assert position_error[first_good] < 0.05
        fault_metrics[kind] = dict(
            start_s=float(replay.times[ticks.start]), restore_s=float(replay.times[first_good]),
            peak_m=float(position_error[ticks.start:first_good].max()),
            restored_m=float(position_error[first_good]),
        )
    stats = dict(
        poses=len(full), lidar_slots=len(events), accepted=counts["accepted"],
        rejected=counts["rejected"], missing=counts["missing"],
        wheel_gyro_rmse_m=float(np.sqrt(np.mean(odometry_error ** 2))),
        localization_rmse_m=float(np.sqrt(np.mean(position_error ** 2))),
        wheel_gyro_yaw_rmse_deg=float(np.sqrt(np.mean(odometry_heading ** 2))),
        localization_yaw_rmse_deg=float(np.sqrt(np.mean(heading_error ** 2))),
        fault_metrics=fault_metrics,
    )
    return estimated, position_error, odometry_error, heading_error, stats


def save_experiment(out, replay, outputs, baseline, events, data, static, reference,
                    obstacles, goal, lidar_in_base):
    estimated, position_error, odometry_error, heading_error, stats = data
    with (out / "poses_100hz.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow([
            "t_s", "x_m", "y_m", "yaw_rad", "forward_m_s", "yaw_rate_rad_s",
            "steer_left_rad", "steer_right_rad", "truth_x_m", "truth_y_m", "truth_yaw_rad",
            "position_error_m", "wheel_gyro_position_error_m",
        ])
        for item, steer, truth, error, base_error in zip(
            outputs, replay.steer, replay.truth, position_error, odometry_error
        ):
            writer.writerow([item.timestamp_s, *item.pose, item.forward_speed_m_s, item.yaw_rate_rad_s,
                             *steer, *truth, error, base_error])
    with (out / "lidar_10hz.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["t_s", "status", "reason", "inlier_ratio", "rmse_m", "self_hit_rays",
                         "prior_error_m", "position_error_m", "yaw_error_deg", "converged", "iterations"])
        for i, (status, info, prior) in events.items():
            writer.writerow([
                replay.times[i], status, info["reason"], info.get("inlier_ratio", ""),
                info.get("rmse", ""), replay.self_hits[i],
                np.linalg.norm(prior[:2] - replay.truth[i, :2]),
                position_error[i], heading_error[i], info.get("converged", ""), info.get("iterations", ""),
            ])
    with (out / "obstacle_checks.csv").open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["stage", "obstacle", "x_start_m", "y_start_m",
                         "forward_range_m", "straight_contact_s", "min_sampled_clearance_m"])
        writer.writerows([stage, name, *xy, d, t, margin] for stage, name, xy, d, t, margin in replay.checks)
    footprint = np.array([[*center, float(size[0])] for _, center, size, _ in obstacles[:3]])
    np.savetxt(out / "static_lidar_points.csv", static, delimiter=",", header="x_m,y_m", comments="")
    first_scan_in_base = transform_points(replay.scans[0], lidar_in_base)
    np.savez_compressed(
        out / "validation.npz", times=replay.times, reference=reference, truth=replay.truth,
        estimated=estimated, baseline=baseline, position_error=position_error,
        odometry_error=odometry_error, heading_error=heading_error, static_scan=static,
        obstacles=footprint, turn_starts=[item[2] for item in replay.checks], goal=goal,
        scan_before=transform_points(first_scan_in_base, events[0][2]),
        scan_after=transform_points(first_scan_in_base, outputs[0].pose),
    )
    (out / "summary.json").write_text(json.dumps(stats, indent=2), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("sensor_results"))
    parser.add_argument("--scene-image", action="store_true", help="Capture the test scene for plot_results (OpenGL).")
    args = parser.parse_args()
    out = args.out
    out.mkdir(parents=True, exist_ok=True)

    static, acc_z, front = validate_interfaces()
    empty = model_for_scene()
    suite = RoverSensors(empty)
    verify_icp_and_wheel_math(suite)
    dry = collect(empty, suite)
    obstacles, names = make_route_obstacles(dry)
    model = model_for_scene(obstacles)
    suite = RoverSensors(model)
    print("Formal model: radius", suite.radius_m, "LiDAR relative to base", suite.lidar_in_base)
    teach = collect(model, suite, capture=True, turn_obstacles=names)
    mapping = PointCloudMapper(suite.lidar_in_base, 0.05)
    raw_frames = []
    for index, scan in teach.scans.items():
        raw_frames.append(mapping.add_scan(scan, teach.truth[index]))
    mapping.save(out / "reference_map.npy")
    reference = PointCloudMapper.load(out / "reference_map.npy")
    assert 100 < len(reference) < sum(map(len, teach.scans.values()))
    replay = collect(model, suite, capture=True, shift=(0.08, -0.06), turn_obstacles=names)
    goal = teach.ends["stop"][1][:2]
    stop_error = float(np.linalg.norm(replay.ends["stop"][1][:2] - goal))
    assert stop_error < 0.20
    assert len(replay.checks) == 3 and min(row[-1] for row in replay.checks) > 0.1
    outputs, baseline, events, faults = localize(suite, reference, replay)
    data = assess(replay, outputs, baseline, events, faults)
    from sensors.tests.evidence import verify_measurements, stress_tests, scene_evidence
    verify_measurements(out, replay)
    stress_tests(out, suite, reference, np.concatenate(raw_frames), replay)
    scene_evidence(out, model, args.scene_image)
    summary = data[-1]
    summary.update(
        static_acc_z_m_s2=acc_z, static_front_range_m=front, map_points=len(reference),
        taught_frames=len(teach.scans), taught_raw_points=sum(map(len, teach.scans.values())),
        replay_frames_with_self_hits=sum(count > 0 for count in replay.self_hits.values()),
        max_self_hit_rays_per_replay_frame=max(replay.self_hits.values()),
        turn_angles_deg=[replay.ends[name][2] for name in ("left_90", "right_60", "left_45")],
        goal_xy_m=goal.tolist(), replay_stop_xy_m=replay.ends["stop"][1][:2].tolist(),
        stop_error_m=stop_error, min_sampled_clearances_m=[row[-1] for row in replay.checks],
    )
    save_experiment(out, replay, outputs, baseline, events, data, static, reference,
                    obstacles, goal, suite.lidar_in_base)
    print(json.dumps(summary, indent=2))
    print("Passed all formal-rover sensor integration checks.")


if __name__ == "__main__":
    main()
