"""Reproducible measurement, perturbation and map-efficiency evidence."""

import csv
import json
from time import perf_counter

import mujoco
import numpy as np

from sensors.icp import PlanarICP
from sensors.localization import Localization
from sensors.odometry import wrap_angle


def verify_measurements(out, run):
    names = ("lf", "rf", "lm", "rm", "lr", "rr")
    header = ["t_s", "stage", "ax", "ay", "az", "gx", "gy", "gz"]
    header += [f"{name}_rad" for name in names] + [f"{name}_rad_s" for name in names]
    header += ["steer_l_rad", "steer_r_rad"]
    stage_names = list(run.ends)
    ends = [run.ends[name][0] for name in stage_names]
    with (out / "raw_sensors_100hz.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        for i, t in enumerate(run.times):
            stage = "rest" if i == 0 else stage_names[np.searchsorted(ends, t)]
            writer.writerow([t, stage, *run.acceleration[i], *run.gyro[i],
                             *run.wheel_angles[i], *run.wheels[i], *run.steer[i]])
    straight = (run.times > 1.0) & (run.times < 2.0)
    assert np.max(np.abs(run.gyro[straight, 2])) < 0.02
    assert np.min(run.wheels[straight].mean(axis=0)) > 1.0
    assert np.max(run.acceleration[(run.times > 0) & (run.times < 0.5), 0]) > 0.1
    # Integrated speed must explain the measured angle change for all six wheels.
    dt = np.diff(run.times)
    integrated = ((run.wheels[1:] + run.wheels[:-1]) / 2).T @ dt
    np.testing.assert_allclose(run.wheel_angles[-1] - run.wheel_angles[0], integrated, atol=0.02)


def stress_tests(out, suite, reference, raw_map, replay):
    icp = PlanarICP(suite.lidar_in_base)
    samples = list(replay.scans)[::30]
    rows = []
    for dx, dy, deg in ((0.10, 0.05, 2), (-0.20, 0.12, -4), (0.30, -0.15, 6)):
        for i in samples:
            initial = replay.truth[i] + [dx, dy, np.deg2rad(deg)]  # Controlled test initialization.
            pose, info = icp.localize(replay.scans[i], reference, initial)
            error = np.linalg.norm(pose[:2] - replay.truth[i, :2])
            yaw = np.rad2deg(wrap_angle(pose[2] - replay.truth[i, 2]))
            rows.append((replay.times[i], dx, dy, deg, info["accepted"], error, yaw))
    with (out / "perturbations.csv").open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["t_s", "dx_m", "dy_m", "dyaw_deg", "accepted", "position_error_m", "yaw_error_deg"])
        w.writerows(rows)

    # Compare full registration on the same live scans with the same initial guesses.
    bench = {}
    for name, target in (("raw", raw_map), ("grid_5cm", reference)):
        elapsed, errors = [], []
        for i in samples[::2]:
            initial = replay.truth[i] + [0.08, -0.05, np.deg2rad(1)]
            start = perf_counter()
            pose, info = icp.localize(replay.scans[i], target, initial)
            elapsed.append(1000 * (perf_counter() - start))
            assert info["accepted"]
            errors.append(float(np.linalg.norm(pose[:2] - replay.truth[i, :2])))
        bench[name] = dict(points=len(target), samples=len(elapsed),
                           median_icp_ms=float(np.median(elapsed)), max_position_error_m=max(errors))

    rng = np.random.default_rng(13)
    gyro_std, gyro_bias, wheel_std, range_std = 0.003, 0.01, 0.03, 0.01
    loc = Localization(suite, reference, suite.initial_pose)
    errors, yaw_errors, accepted = [], [], 0
    for i, t in enumerate(replay.times):
        gyro = replay.gyro[i] + rng.normal(0, gyro_std, 3) + [0, 0, gyro_bias]
        wheels = replay.wheels[i] + rng.normal(0, wheel_std, 6)
        loc.predict(t, wheels, replay.steer[i], gyro)
        if i in replay.scans:
            scan = replay.scans[i]
            lengths = np.linalg.norm(scan, axis=1)
            noisy = lengths + rng.normal(0, range_std, len(scan))
            valid = (noisy > 0) & (noisy <= 10.0)
            scan = scan[valid] * (noisy[valid] / lengths[valid])[:, None]
            accepted += int(loc.update_lidar(t, scan)["accepted"])
        pose = loc.get_estimate().pose
        errors.append(np.linalg.norm(pose[:2] - replay.truth[i, :2]))
        yaw_errors.append(np.rad2deg(wrap_angle(pose[2] - replay.truth[i, 2])))
    rms = float(np.sqrt(np.mean(np.square(errors))))
    assert accepted >= 0.95 * len(replay.scans) and rms < 0.05
    assert all(row[4] and row[5] < 0.05 and abs(row[6]) < 1.0 for row in rows)
    report = dict(seed=13, perturbation_trials=len(rows), perturbation_accepted=sum(bool(r[4]) for r in rows),
                  perturbation_max_m=max(r[5] for r in rows), perturbation_max_deg=max(abs(r[6]) for r in rows),
                  gyro_std_rad_s=gyro_std, gyro_z_bias_rad_s=gyro_bias, wheel_std_rad_s=wheel_std,
                  range_std_m=range_std, noisy_scans=len(replay.scans), noisy_accepted=accepted,
                  noisy_rmse_m=rms, noisy_yaw_rmse_deg=float(np.sqrt(np.mean(np.square(yaw_errors)))),
                  map_benchmark=bench)
    (out / "robustness.json").write_text(json.dumps(report, indent=2), encoding="utf-8")


def scene_evidence(out, model, render):
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    from sensors.lidar import PlanarLidar
    from sensors.readings import RoverSensors
    suite = RoverSensors(model)
    site = data.site(suite.lidar_site)
    sensor_xy = site.xpos[:2]
    scan = PlanarLidar(model).scan(data)
    geom = [model.geom(i) for i in range(model.ngeom) if model.geom(i).name.startswith("test_")]
    np.savez_compressed(out / "scene_geometry.npz", lidar_xy=sensor_xy, scan=scan,
                        centers=[g.pos[:2] for g in geom], sizes=[g.size for g in geom],
                        cylinders=[int(g.type[0]) == int(mujoco.mjtGeom.mjGEOM_CYLINDER) for g in geom])
    if render:
        camera = mujoco.MjvCamera()
        camera.lookat[:] = [3.7, 4.3, 0.0]
        camera.distance, camera.azimuth, camera.elevation = 22.0, 115.0, -62.0
        with mujoco.Renderer(model, height=540, width=900) as renderer:
            renderer.update_scene(data, camera=camera)
            np.save(out / "scene_rgb.npy", renderer.render(), allow_pickle=False)
