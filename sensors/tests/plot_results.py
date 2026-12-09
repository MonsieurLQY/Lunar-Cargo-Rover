"""Render formal-rover sensor acceptance figures from saved measurements."""

import argparse
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
from matplotlib.patches import Rectangle
import numpy as np
import yaml

matplotlib.rcParams.update({
    "font.family": "sans-serif",
    "font.sans-serif": ["Microsoft YaHei", "SimHei", "Noto Sans CJK SC", "DejaVu Sans"],
    "axes.unicode_minus": False,
})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("sensor_results"))
    args = parser.parse_args()
    out = args.out
    summary = json.loads((out / "summary.json").read_text(encoding="utf-8"))
    teal, tan, gray = "#087D85", "#AA5930", "#ACBBC3"
    with np.load(out / "validation.npz", allow_pickle=False) as data:
        ref, truth, fused = (data[k] for k in ("reference", "truth", "estimated"))
        time, error, odo_error = (data[k] for k in ("times", "position_error", "odometry_error"))
        before, after = data["scan_before"], data["scan_after"]
        baseline = data["baseline"]
        obstacles, starts, goal = (data[k] for k in ("obstacles", "turn_starts", "goal"))
    fig, axes = plt.subplots(2, 2, figsize=(11.7, 9.3), layout="constrained",
                             gridspec_kw={"height_ratios": (1.55, 1)})
    route, match, history, continuity = axes.flat
    fig.suptitle("正式六轮月面车 · 传感器与联合定位验收", fontweight="bold", fontsize=19)
    route.scatter(*ref.T, color=gray, s=8, label="正式车示教地图")
    route.plot(*truth[:, :2].T, color="#263138", lw=1.4, linestyle="--", label="复驶真值", zorder=4)
    route.plot(*fused[:, :2].T, color=teal, lw=2.4, label="联合定位轨迹", zorder=3)
    route.scatter(*goal, marker="*", s=130, color="#9D315D", zorder=6)
    route.annotate("停车目标", goal, xytext=(-6, 12), textcoords="offset points", ha="right", fontsize=9)
    for i, (start, rock, label) in enumerate(zip(starts, obstacles, ("A", "B", "C"))):
        xy, r = rock[:2], rock[2]
        direction = xy - start
        end = xy - direction / np.linalg.norm(direction) * r
        route.plot(*np.vstack([start, end]).T, color="#9B6A49", linestyle="--", alpha=0.9,
                   label="直行延长线" if i == 0 else None)
        route.add_patch(Circle(xy, r, facecolor="#FADECB", edgecolor=tan, zorder=5))
        route.text(*xy, label, va="center", ha="center", color="#75401F", fontsize=9, zorder=6)
    route.legend(fontsize=8, loc="upper left")
    route.set(title="按三处障碍物绕行", xlabel="地图 X（m）", ylabel="地图 Y（m）")
    match.scatter(*ref.T, color=gray, s=8, label="示教地图")
    match.scatter(*before.T, color=tan, s=12, marker="x", label="里程计初值")
    match.scatter(*after.T, color=teal, s=9, label="ICP 对齐后")
    match.legend(fontsize=8, loc="upper left")
    match.set(title="复驶第一帧配准对比", xlabel="地图 X（m）", ylabel="地图 Y（m）")
    for ax in (route, match):
        ax.set_aspect("equal")

    history.plot(time, odo_error, color=tan, lw=1.8, label="轮速与陀螺仪里程计")
    history.plot(time, error, color=teal, lw=1.8, label="联合定位")
    history.set(title="全程位置误差", xlabel="复驶时间（s）", ylabel="平面误差（m）")
    history.legend(fontsize=8, loc="upper left")
    continuity.plot(time, 100 * error, color=teal, lw=1.6, label="100 Hz 联合定位输出")
    for kind, label, fill in (("rejected", "点云失配", "#F4D7B6"),
                              ("missing", "雷达缺帧", "#E3D8F1")):
        test = summary["fault_metrics"][kind]
        continuity.axvspan(test["start_s"], test["restore_s"], color=fill, zorder=0, label=label)
        continuity.scatter(test["restore_s"], 100 * test["restored_m"], color=teal, s=30, zorder=4)
    continuity.set(title="转弯期间的雷达故障与恢复", xlabel="复驶时间（s）", ylabel="平面误差（cm）")
    continuity.legend(fontsize=8, loc="upper right")
    for ax in axes.flat:
        ax.set_axisbelow(True)
        ax.grid(color="#D8E2E9", linestyle=":", lw=0.8)
        ax.spines[["top", "right"]].set_visible(False)
    fig.savefig(out / "formal_sensor_validation.png", dpi=170)
    plt.close(fig)
    fig, (track, yaw) = plt.subplots(1, 2, figsize=(11, 4.8), layout="constrained")
    for series, name, color in ((baseline, "轮速和陀螺仪", tan), (fused, "联合定位", teal),
                                (truth, "MuJoCo 真值", "#22313C")):
        track.plot(*series[:, :2].T, label=name, color=color,
                   linestyle="--" if series is truth else "-", linewidth=1.5)
        if series is not truth:
            diff = (series[:, 2] - truth[:, 2] + np.pi) % (2 * np.pi) - np.pi
            yaw.plot(time, np.rad2deg(diff), label=name, color=color)
    track.set(title="同一复驶的三条轨迹", xlabel="地图 X（m）", ylabel="地图 Y（m）", aspect="equal")
    yaw.set(title="航向估计值减去真值", xlabel="复驶时间（s）", ylabel="航向误差（°）")
    for ax in (track, yaw):
        ax.legend()
        ax.grid(alpha=.22)
    fig.savefig(out / "odometry_comparison.png", dpi=160)
    plt.close(fig)
    plot_scene(out)
    plot_mounts(out)


def plot_scene(out):
    fig, (overview, plot) = plt.subplots(1, 2, figsize=(11, 5), layout="constrained")
    with np.load(out / "scene_geometry.npz") as d:
        x, y = d["lidar_xy"]
        scan = d["scan"]
        for center, size, cyl in zip(d["centers"], d["sizes"], d["cylinders"]):
            xy = center - [x, y]
            shape = (Circle(xy, size[0]) if cyl else Rectangle(xy-size[:2], *(2*size[:2])))
            shape.set_facecolor("#E4CAB3")
            plot.add_patch(shape)
        plot.add_patch(Circle((0, 0), 10, fill=False, ls="--", ec="#9DADB3"))
        for endpoint in scan[::5]:
            plot.plot([0, endpoint[0]], [0, endpoint[1]], lw=.65, color="#AAD8D4")
        plot.scatter(*scan.T, s=8, color="#00676D", label="有效回波")
        plot.scatter(0, 0, marker="^", color="#914F33", label="车顶雷达")
        plot.set(xlim=(-10.8, 10.8), ylim=(-10.8, 10.8), aspect="equal", title="同一初始位姿的二维水平扫描",
                 xlabel="雷达局部 X（m，向前）", ylabel="雷达局部 Y（m，向左）")
        plot.legend(loc="lower left", fontsize=8)
        if (out / "scene_rgb.npy").exists():
            overview.imshow(np.load(out / "scene_rgb.npy"))
            overview.set_title("MuJoCo 测试场景")
            overview.axis("off")
        else:
            overview.scatter(*d["centers"].T, c="#906144", label="场景障碍物中心")
            overview.scatter(x, y, c="#007279", marker="^", label="车顶雷达")
            overview.set(aspect="equal", title="MuJoCo 场景几何俯视", xlabel="地图 X（m）", ylabel="地图 Y（m）")
            overview.legend()
    fig.savefig(out / "scene_and_scan.png", dpi=165)
    plt.close(fig)


def plot_mounts(out):
    with (Path(__file__).resolve().parents[1] / "config.yaml").open(encoding="utf-8") as f:
        params = yaml.safe_load(f)
    sensors = params["sensors"]
    body_z = params["coordinate_frames"]["rover_body_initial_world_pos_m"][2]
    fig, ax = plt.subplots(figsize=(10, 4.5), layout="constrained")
    ax.add_patch(Rectangle((-.82, .2), 1.72, .21, fc="#D7E1E5"))
    ax.add_patch(Rectangle((.45, .41), .38, .63, fc="#D7E1E5"))
    for name, (x, _, z) in params["geometry"]["wheel_centers_in_rover_frame_m"].items():
        if "left" in name:
            ax.add_patch(Circle((x, z+body_z), params["geometry"]["r_wheel_radius_m"],
                                fc="#86939A", ec="white"))
    labels = (("lidar_front_top", "顶部导航雷达（水平）", (.15, 1.48)),
              ("lidar_front_down", "前下视雷达（俯视 30°）", (1.13, 1.0)),
              ("lidar_rear", "后雷达（向后）", (-1.45, .83)),
              ("camera_front", "前相机（向前）", (1.10, .59)),
              ("camera_rear", "后相机（向后）", (-1.55, .58)),
              ("imu_site", "车体 IMU", (-.25, .81)))
    for name, label, pos in labels:
        x, _, z = sensors[name]["pos_in_rover_frame_m"]
        ax.scatter(x, z+body_z, color="#086D70", zorder=4)
        ax.annotate(f"{label}\n离地 {z+body_z:.3f} m", (x,z+body_z), xytext=pos,
                    arrowprops=dict(arrowstyle="-",color="#457B7D"), fontsize=9, ha="center")
    ax.axhline(1.125, color="#3B8A8D", ls="--", lw=.8)
    ax.axhline(0, color="#8C969C", lw=.8)
    ax.set(xlim=(-1.9,1.8), ylim=(-.12,1.72), aspect="equal", xlabel="相对车体原点 X（m，向右为车头）",
           ylabel="离地高度（m）", title="传感器安装侧视图（车体轮廓简化，左右车轮投影重合）")
    fig.savefig(out / "mounts.png", dpi=165)
    plt.close(fig)


if __name__ == "__main__":
    main()
