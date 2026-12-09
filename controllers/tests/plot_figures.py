# -*- coding: utf-8 -*-
"""生成报告用图（工程风格线条图，300 dpi）。"""
from __future__ import annotations

import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import (Arc, FancyArrowPatch, FancyBboxPatch, Polygon,
                                Rectangle)

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from ackermann import AckermannConverter
from kinematics import VehicleParams
from reference_path import ReferencePath

plt.rcParams.update({
    "font.sans-serif": ["Noto Sans CJK SC", "DejaVu Sans"],
    "font.family": "sans-serif",
    "axes.unicode_minus": False,
    "axes.linewidth": 0.8,
    "grid.linewidth": 0.4,
    "grid.alpha": 0.45,
    "lines.linewidth": 1.4,
    "xtick.direction": "in",
    "ytick.direction": "in",
    "savefig.dpi": 300,
    "figure.dpi": 120,
})

FIG = os.path.join(os.path.dirname(HERE), "figures")
os.makedirs(FIG, exist_ok=True)
P = VehicleParams()
conv = AckermannConverter(P)
DATA = os.path.join(HERE, "data")
res = json.load(open(os.path.join(HERE, "results.json"), encoding="utf-8"))


def save(fig, name):
    path = os.path.join(FIG, name)
    fig.savefig(path, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print("saved", path)


# ------------------------------------------------------------------ 图1 坐标系与车轮布置
def fig_layout():
    """图1 车体坐标系、三轴位置与六轮布置（按结构设计报告表 2-1/2-2 尺寸）。"""
    fig, ax = plt.subplots(figsize=(5.90, 4.55))
    ax.set_xlim(-1.32, 1.92)
    ax.set_ylim(-1.28, 1.22)
    ax.set_aspect("equal")
    ax.axis("off")

    bw, xf, xr = 0.35, P.x_front, P.x_rear
    b = P.half_track
    # ---- 车身轮廓（底盘 0.70 m 宽，x：-0.82 ~ +0.90）
    ax.add_patch(FancyBboxPatch((-0.82, -bw), 1.72, 2 * bw,
                                boxstyle="round,pad=0,rounding_size=0.06",
                                facecolor="#f6f6f6", edgecolor="0.15", lw=1.1, zorder=1))
    # 前部收窄鼻锥（宽 0.50 m）
    ax.add_patch(plt.Polygon([(0.42, -bw), (0.90, -0.25), (0.90, 0.25), (0.42, bw)],
                             closed=True, facecolor="#f6f6f6", edgecolor="0.15",
                             lw=0.8, ls=(0, (4, 2)), zorder=1))


    # ---- 三根轴线
    for x_ax, lab in [(xf, "前轴"), (P.x_middle, "中轴"), (xr, "后轴")]:
        ax.plot([x_ax, x_ax], [-bw - 0.10, bw + 0.10], color="0.55", lw=0.7,
                ls=(0, (7, 2, 1, 2)), zorder=2)


    # ---- 六个车轮（0.44 x 0.15 轮胎，前两轮带转向角示意）
    pos = P.wheel_positions
    names = {"front_left": "FL", "front_right": "FR", "middle_left": "ML",
             "middle_right": "MR", "rear_left": "RL", "rear_right": "RR"}
    d_show = {"front_left": math.radians(18.0), "front_right": math.radians(12.0)}
    for name, (x, y) in pos.items():
        ang = d_show.get(name, 0.0)
        wl, ww = 0.44, 0.15
        ca, sa = math.cos(ang), math.sin(ang)
        pts = [(x + dx * ca - dy * sa, y + dx * sa + dy * ca)
               for dx, dy in [(-wl / 2, -ww / 2), (wl / 2, -ww / 2),
                              (wl / 2, ww / 2), (-wl / 2, ww / 2)]]
        ax.add_patch(Polygon(pts, closed=True, facecolor="0.30", edgecolor="k",
                             lw=0.6, zorder=4))
        ax.plot(x, y, "+", ms=4.2, mew=0.8, color="w", zorder=5)
        sgn = 1 if y > 0 else -1
        ax.annotate(names[name], xy=(x, y), xytext=(x, sgn * (b + 0.21)),
                    ha="center", va="center", fontsize=10.0, zorder=6,
                    arrowprops=dict(arrowstyle="-", lw=0.4, color="0.5",
                                    shrinkA=0, shrinkB=1.5))

    # ---- 车体坐标系（原点 P 在 rover 根节点投影）
    ax.plot(0, 0, "o", ms=4.6, color="k", zorder=6)
    ax.plot([0, 0.90], [0, 0], color="k", lw=0.9, ls=(0, (5, 2)), zorder=3)
    ax.annotate("", xy=(1.72, 0), xytext=(0.90, 0),
                arrowprops=dict(arrowstyle="-|>", lw=1.0, color="k"))
    ax.plot([0, 0], [0, 0.30], color="k", lw=0.9, ls=(0, (5, 2)), zorder=3)
    ax.annotate("", xy=(0, 0.31), xytext=(0, 0.02),
                arrowprops=dict(arrowstyle="-|>", lw=1.0, color="k"))
    ax.text(1.74, 0.05, r"$X_b$（前进）", fontsize=11.0, ha="right", va="bottom")
    ax.text(0.06, 0.20, r"$Y_b$（左）", fontsize=10.6, ha="left", va="bottom")
    ax.text(-0.05, -0.09, r"$P$（原点）", fontsize=9.0, ha="left", va="top",
            zorder=7, bbox=dict(fc="white", ec="none", pad=0.8, alpha=0.9))

    # ---- 尺寸标注
    def dim(p1, p2, text, off=(0, 0), rot=0, fs=8.2):
        ax.annotate("", xy=p2, xytext=p1,
                    arrowprops=dict(arrowstyle="<|-|>", lw=0.5, color="0.15",
                                    shrinkA=0, shrinkB=0, mutation_scale=6))
        ax.text((p1[0] + p2[0]) / 2 + off[0], (p1[1] + p2[1]) / 2 + off[1], text,
                fontsize=fs, ha="center", va="center", rotation=rot,
                bbox=dict(fc="white", ec="none", pad=0.6))

    xb = -1.14
    for yy in (b, -b):
        ax.plot([-0.82, xb - 0.02], [yy, yy], color="0.65", lw=0.4, ls=(0, (2, 2)))
    dim((xb, -b), (xb, b), r"$B$ = %.2f m" % P.track_width, off=(-0.06, 0), rot=90)

    yd = 0.98
    dim((P.x_middle, yd), (xf, yd), r"$L_1$ = %.2f m" % P.L1, off=(0, 0.10))
    dim((xr, yd), (P.x_middle, yd), r"$L_2$ = %.2f m" % P.L2, off=(0, 0.10))
    for xx in (xr, P.x_middle, xf):
        ax.plot([xx, xx], [bw + 0.02, yd], color="0.8", lw=0.4)

    yd2 = -1.10
    dim((P.rear_center_x, yd2), (xf, yd2),
        r"$L_{eff}$ = %.3f m" % P.wheelbase, off=(0, -0.12))
    ax.plot([P.rear_center_x, P.rear_center_x], [yd2, bw + 0.02], color="0.8", lw=0.4)
    ax.plot(P.rear_center_x, 0, "v", ms=4.4, color="0.25", zorder=6)
    ax.text(P.rear_center_x + 0.04, -0.285, r"$X_{rc}$ = %.3f m（等效后轴中心）" % P.rear_center_x,
            fontsize=7.8, ha="left", va="center", color="0.25", zorder=7,
            bbox=dict(fc="white", ec="none", pad=0.6))

    # ---- 前轮转角画法
    for yy, dd, lab in [(b, d_show["front_left"], r"$\delta_{FL}$"),
                        (-b, d_show["front_right"], r"$\delta_{FR}$")]:
        ax.plot([xf - 0.22, xf + 0.42], [yy, yy], color="0.55", lw=0.5,
                ls=(0, (4, 2)), zorder=5)
        ax.plot([xf, xf + 0.36 * math.cos(dd)], [yy, yy + 0.36 * math.sin(dd)],
                color="k", lw=0.7, zorder=6)
        ax.add_patch(Arc((xf, yy), 0.34, 0.34, theta1=0, theta2=math.degrees(dd),
                         color="k", lw=0.7, zorder=6))
        ax.text(xf + 0.56, yy + (0.15 if yy > 0 else -0.17), lab, fontsize=10.2,
                ha="center", va="center")
    save(fig, "fig01_coordinate_layout.png")


# ------------------------------------------------------------------ 图2 阿克曼几何
def fig_ackermann():
    """图2 阿克曼转向几何：两前轮法线交于车体纵向中心线上的 ICR。"""
    L, b = P.wheelbase, P.half_track
    v_show, w_show = 0.5, 0.25            # κ = 0.5 1/m，接近最大转角
    d = conv.steering_angles(v_show, w_show)
    cot_c = 0.5 * (1.0 / math.tan(float(d[0])) + 1.0 / math.tan(float(d[1])))
    R = L * cot_c                          # 车体中心线到 ICR 的距离
    C = np.array([0.0, R])

    fig, ax = plt.subplots(figsize=(5.00, 4.45))
    ax.set_xlim(-1.62, 2.62)
    ax.set_ylim(-1.32, R + 0.46)
    ax.set_aspect("equal")
    ax.axis("off")

    bw = 0.35
    ax.add_patch(FancyBboxPatch((-0.82, -bw), 1.72, 2 * bw,
                                boxstyle="round,pad=0,rounding_size=0.06",
                                facecolor="#f5f5f5", edgecolor="0.2", lw=1.0, zorder=1))
    ax.plot([0, 0], [-bw - 0.55, R], color="0.55", lw=0.6,
            ls=(0, (8, 2, 1, 2)), zorder=1)
    ax.text(0, -bw - 0.62, "车辆纵向中心线", fontsize=8.4, color="0.4", ha="center")

    ax.plot(0, 0, "o", ms=4.2, color="k", zorder=6)
    ax.text(0.10, -0.22, r"$P$", fontsize=11.4, fontweight="bold")

    for xw, yw, dw, lab in [(P.x_front, b, d[0], "FL"), (P.x_front, -b, d[1], "FR")]:
        wl, ww = 0.44, 0.15
        ca, sa = math.cos(dw), math.sin(dw)
        pts = [(xw + dx * ca - dy * sa, yw + dx * sa + dy * ca)
               for dx, dy in [(-wl/2, -ww/2), (wl/2, -ww/2), (wl/2, ww/2), (-wl/2, ww/2)]]
        ax.add_patch(Polygon(pts, closed=True, fc="0.30", ec="k", lw=0.7, zorder=4))
        ax.plot([xw, C[0]], [yw, C[1]], color="k", lw=0.8, ls=(0, (6, 3)), zorder=3)
        ax.add_patch(Arc((xw, yw), 0.86, 0.86, theta1=0, theta2=math.degrees(dw),
                         color="k", lw=0.8, zorder=5))
        ax.plot([xw - 0.24, xw + 0.40], [yw, yw], color="0.6", lw=0.5,
                ls=(0, (4, 2)), zorder=3)
        ax.text(xw - 0.42, yw + (0.05 if yw > 0 else -0.05), lab, fontsize=9.4,
                ha="center", va="center")

    ax.annotate(r"$\delta_{FL}$ = %.1f°（内侧轮）" % math.degrees(d[0]),
                xy=(P.x_front + 0.16, b + 0.14), xytext=(1.66, 1.32),
                fontsize=9.4, ha="left", va="center",
                arrowprops=dict(arrowstyle="-", lw=0.5, color="0.35"))
    ax.annotate(r"$\delta_{FR}$ = %.1f°（外侧轮）" % math.degrees(d[1]),
                xy=(P.x_front + 0.16, -b - 0.14), xytext=(1.66, -1.10),
                fontsize=9.4, ha="left", va="center",
                arrowprops=dict(arrowstyle="-", lw=0.5, color="0.35"))

    ax.plot(*C, "o", ms=3.9, color="k", zorder=6)
    ax.text(C[0] + 0.12, C[1] + 0.04, r"$O$（瞬时转弯中心 ICR）", fontsize=9.4,
            va="bottom")
    ax.annotate("", xy=(0, R - 0.03), xytext=(0, 0.10),
                arrowprops=dict(arrowstyle="<|-|>", lw=0.7, color="0.2"))
    ax.text(-0.09, R * 0.50, r"$R=L_{eff}/\tan\delta$", fontsize=10.0, rotation=90,
            va="center", ha="center")
    ax.text(-1.58, R - 0.02,
            "两前轮法线交于同一点 O\n"
            r"$\cot\delta_{FR}-\cot\delta_{FL}=2B/L_{eff}$",
            fontsize=8.0, color="0.3", ha="left", va="top")
    save(fig, "fig02_ackermann_geometry.png")


# ------------------------------------------------------------------ 图3 前轮转角曲线
def fig_steering():
    kmax = P.max_curvature
    fig, axes = plt.subplots(1, 2, figsize=(7.35, 2.92))

    # (a) 转角 vs 曲率
    ax = axes[0]
    kappa = np.linspace(-kmax, kmax, 161)
    d = np.array([conv.steering_from_curvature(k) for k in kappa])
    ax.plot(kappa, np.degrees(d[:, 0]), "k-", label=r"$\delta_{FL}$（左前轮）")
    ax.plot(kappa, np.degrees(d[:, 1]), "--", color="0.35", label=r"$\delta_{FR}$（右前轮）")
    ax.axhline(35, color="0.6", lw=0.7, ls=":")
    ax.axhline(-35, color="0.6", lw=0.7, ls=":")
    ax.text(-0.50, 36.4, r"$\delta_{max}=35°$（限幅）", fontsize=8.6, color="0.45",
            va="bottom")
    ax.axhline(0, color="0.8", lw=0.5); ax.axvline(0, color="0.8", lw=0.5)
    ax.set_xlabel(r"路径曲率 $\kappa$ / m$^{-1}$")
    ax.set_ylabel("前轮目标转向角 / (°)")
    ax.set_title(r"(a) 转角随曲率变化（$\kappa_{max}$=%.3f m$^{-1}$）" % kmax, fontsize=11.4)
    ax.set_xlim(-1.0, 21.0)
    ax.set_ylim(-0.7, 9.6)
    ax.grid(True, ls=":"); ax.legend(fontsize=8.6, loc="upper right")
    ax.tick_params(labelsize=8)

    # (b) 转角 vs 偏航角速度（不同速度）
    ax = axes[1]
    for vv, sty, cl in [(0.2, "-", "k"), (0.5, "--", "0.4"), (1.0, "-.", "0.65")]:
        w = np.linspace(-vv * kmax, vv * kmax, 121)
        dd = np.array([conv.steering_angles(vv, wi) for wi in w])
        ax.plot(w, np.degrees(dd[:, 0]), color=cl, ls=sty, lw=1.2,
                label=r"$v=%.1f$ m/s（$\delta_{FL}$）" % vv)
    ax.axhline(35, color="0.6", lw=0.7, ls=":")
    ax.axhline(-35, color="0.6", lw=0.7, ls=":")
    ax.set_xlabel(r"偏航角速度 $\omega$ / (rad/s)")
    ax.set_ylabel("左前轮目标转向角 / (°)")
    ax.set_title(r"(b) 同一 $\omega$ 下转角随速度变化（曲率约束生效）", fontsize=11.4)
    ax.set_ylim(-42, 42)
    ax.grid(True, ls=":"); ax.legend(fontsize=8.6, loc="upper right")
    ax.tick_params(labelsize=8)

    fig.tight_layout()
    save(fig, "fig03_steering_curves.png")


# ------------------------------------------------------------------ 图4 测试轨迹
def fig_paths():
    paths = {"直线": ReferencePath.straight(20.0, 0.05),
             "圆弧（R=4 m）": ReferencePath.circular_arc(4.0, 180.0, 0.05),
             "S 形（R=4 m）": ReferencePath.s_curve(4.0, 2.0, 2.5, 3.0, 0.05)}
    fig = plt.figure(figsize=(7.35, 4.80))
    gs = fig.add_gridspec(2, 1, height_ratios=[1.45, 1], hspace=0.42)
    ax = fig.add_subplot(gs[0])
    gs2 = gs[1].subgridspec(1, 3, wspace=0.35)
    for i, (name, pth) in enumerate(paths.items()):
        ax.plot(pth.points[:, 0], pth.points[:, 1], lw=1.5,
                label="%s，$s$=%.1f m，$N$=%d" % (name, pth.length, len(pth.points)))
        ax.plot(pth.points[0, 0], pth.points[0, 1], "o", ms=3.60, mfc="white", mec="k")
    ax.set_aspect("equal")
    ax.set_xlabel("$x$ / m"); ax.set_ylabel("$y$ / m")
    ax.set_title("(a) 三种测试参考轨迹（圆点为首点）", fontsize=12.0)
    ax.set_xlim(-1.0, 21.0)
    ax.set_ylim(-0.7, 9.6)
    ax.grid(True, ls=":"); ax.legend(fontsize=8.6, loc="upper right")
    ax.tick_params(labelsize=8)

    for j, (name, pth) in enumerate(paths.items()):
        a = fig.add_subplot(gs2[0, j])
        k = np.array([pth.curvature_at(i) for i in range(len(pth.points))])
        a.plot(pth.s, k, "k-", lw=1.2)
        a.set_xlabel("弧长 $s$ / m", fontsize=9.6)
        a.set_ylabel("曲率 $\\kappa$ / m$^{-1}$", fontsize=9.6)
        a.set_title("(%s) %s 曲率序列" % ("bcd"[j], name), fontsize=10.8)
        a.grid(True, ls=":"); a.tick_params(labelsize=7.5)
        a.set_ylim(-0.35, 0.35)
    save(fig, "fig04_test_paths.png")


# ------------------------------------------------------------------ 图5 六轮转速
def fig_wheel_speeds():
    sw = res["wheel_sweep"]
    k = np.array([r["kappa"] for r in sw])
    order = P.wheel_order
    fig, axes = plt.subplots(1, 2, figsize=(7.50, 3.00))
    ax = axes[0]
    styles = {"front_left": "-", "front_right": "--", "middle_left": "-.",
              "middle_right": (0, (3, 1, 1, 1)), "rear_left": (0, (6, 1, 1, 1, 1, 1)),
              "rear_right": (0, (1, 1))}
    marks = {"front_left": "o", "front_right": "s", "middle_left": "^",
             "middle_right": "v", "rear_left": "D", "rear_right": "x"}
    colors = {"front_left": "k", "front_right": "0.25", "middle_left": "0.40",
              "middle_right": "0.55", "rear_left": "0.70", "rear_right": "0.85"}
    labels = {"front_left": "左前 FL", "front_right": "右前 FR", "middle_left": "左中 ML",
              "middle_right": "右中 MR", "rear_left": "左后 RL", "rear_right": "右后 RR"}
    for name in order:
        y = [r[name] for r in sw]
        ax.plot(k, y, color=colors[name], ls=styles[name], lw=1.1,
                marker=marks[name], markevery=20, ms=2.88, mfc="none",
                label=labels[name])
    ax.set_xlabel(r"路径曲率 $\kappa$ / m$^{-1}$")
    ax.set_ylabel(r"车轮目标转速 $\Omega_i$ / (rad/s)")
    ax.set_title(r"(a) $v=0.5$ m/s 时六轮转速随曲率变化", fontsize=12.0)
    ax.set_ylim(1.50, 3.66)
    ax.set_yticks([1.6, 1.8, 2.0, 2.2, 2.4, 2.6, 2.8, 3.0])
    ax.grid(True, ls=":"); ax.legend(fontsize=8.0, ncol=3, loc="upper center",
                                    columnspacing=0.9, handlelength=1.8)
    ax.tick_params(labelsize=8)

    ax = axes[1]
    w = res["wheel"]
    x = np.arange(6)
    wd = 0.26
    cases = [("straight", "直行 $v$=0.5, $\\omega$=0", "0.75"),
             ("left_k02", "左转 $\\omega$=0.1", "0.45"),
             ("right_k02", "右转 $\\omega$=-0.1", "0.15")]
    for i, (key, lab, c) in enumerate(cases):
        vals = [w[key]["speeds"][n] for n in order]
        ax.bar(x + (i - 1) * wd, vals, wd, color=c, edgecolor="k", lw=0.5, label=lab)
    ax.set_xticks(x)
    ax.set_xticklabels(["FL", "FR", "ML", "MR", "RL", "RR"], fontsize=8.4)
    ax.set_ylabel(r"目标转速 / (rad/s)")
    ax.set_title("(b) 直行与左右转弯工况轮速对比", fontsize=12.0)
    ax.grid(True, axis="y", ls=":")
    ax.legend(fontsize=8.2, loc="upper left", handlelength=1.6)
    ax.tick_params(labelsize=8)
    ax.set_ylim(0, 3.85)
    fig.tight_layout()
    save(fig, "fig05_wheel_speeds.png")


# ------------------------------------------------------------------ 图6 跟踪实验轨迹
def fig_experiments():
    names = [("exp_straight_ey", "直线：初始横向偏差 0.5 m"),
             ("exp_circular", "圆弧：初始横向偏差 0.3 m"),
             ("exp_s_curve", "S 形：位置+航向联合偏差"),
             ("exp_disturb", "直线：行驶途中扰动（5 s）")]
    paths = {"exp_straight_ey": ReferencePath.straight(20.0, 0.05),
             "exp_circular": ReferencePath.circular_arc(4.0, 180.0, 0.05),
             "exp_s_curve": ReferencePath.s_curve(4.0, 2.0, 2.5, 3.0, 0.05),
             "exp_disturb": ReferencePath.straight(20.0, 0.05)}
    fig, axes = plt.subplots(2, 2, figsize=(7.35, 5.25))
    for ax, (key, title) in zip(axes.ravel(), names):
        d = np.load(os.path.join(DATA, key + ".npz"))
        pth = paths[key]
        ax.plot(pth.points[:, 0], pth.points[:, 1], "--", color="0.55", lw=1.0,
                label="参考轨迹")
        ax.plot(d["x"], d["y"], "k-", lw=1.2, label="实际轨迹")
        ax.plot(d["x"][0], d["y"][0], "o", ms=4.50, mfc="white", mec="k", mew=1.0)
        if key in ("exp_circular", "exp_s_curve"):
            ax.set_aspect("equal")
        else:
            ax.set_ylim(*((-0.85, 0.62) if key == "exp_disturb" else (-0.85, 0.28)))
            ax.text(0.985, 0.06, "纵轴比例放大", transform=ax.transAxes,
                    fontsize=8.4, color="0.4", ha="right")
        ax.set_xlabel("$x$ / m", fontsize=9.6); ax.set_ylabel("$y$ / m", fontsize=9.6)
        ax.set_title(title, fontsize=10.8)
        ax.grid(True, ls=":"); ax.tick_params(labelsize=7.5)
    h, l = axes[0, 0].get_legend_handles_labels()
    fig.legend(h, l, loc="lower center", ncol=2, frameon=False, fontsize=9.2,
               bbox_to_anchor=(0.5, -0.01), handlelength=2.6, columnspacing=2.4)
    fig.tight_layout(rect=(0, 0.035, 1, 1))
    save(fig, "fig06_experiment_paths.png")


# ------------------------------------------------------------------ 图7 误差与指令曲线
def fig_errors():
    d = np.load(os.path.join(DATA, "exp_disturb.npz"))
    d2 = np.load(os.path.join(DATA, "exp_s_curve.npz"))
    fig, axes = plt.subplots(2, 2, figsize=(7.35, 4.95))

    ax = axes[0, 0]
    ax.plot(d["t"], d["e_y"], "k-", lw=1.1, label="直线工况（扰动）")
    ax.plot(d2["t"], d2["e_y"], "-", color="0.45", lw=1.0, label="S 形工况")
    ax.axhline(0.1, color="0.6", lw=0.7, ls="--")
    ax.axhline(-0.1, color="0.6", lw=0.7, ls="--")
    ax.set_xlabel("时间 / s", fontsize=9.6); ax.set_ylabel("横向误差 $e_y$ / m", fontsize=9.6)
    ax.set_title("(a) 横向误差", fontsize=10.8)
    ax.grid(True, ls=":"); ax.legend(fontsize=8.4); ax.tick_params(labelsize=7.5)

    ax = axes[0, 1]
    ax.plot(d["t"], np.degrees(d["e_psi"]), "k-", lw=1.1, label="直线工况（扰动）")
    ax.plot(d2["t"], np.degrees(d2["e_psi"]), "-", color="0.45", lw=1.0, label="S 形工况")
    ax.axhline(5, color="0.6", lw=0.7, ls="--"); ax.axhline(-5, color="0.6", lw=0.7, ls="--")
    ax.set_xlabel("时间 / s", fontsize=9.6); ax.set_ylabel("航向误差 $e_\\psi$ / (°)", fontsize=9.6)
    ax.set_title("(b) 航向误差", fontsize=10.8)
    ax.grid(True, ls=":"); ax.legend(fontsize=8.4); ax.tick_params(labelsize=7.5)

    ax = axes[1, 0]
    ax.plot(d["t"], d["v"], "k-", lw=1.1, label="$v$")
    ax.set_xlabel("时间 / s", fontsize=9.6); ax.set_ylabel("$v$ / (m/s)", fontsize=9.6)
    ax.set_title("(c) 前进速度（左轴）与偏航角速度（右轴）", fontsize=10.8)
    ax.grid(True, ls=":"); ax.tick_params(labelsize=7.5)
    ax2 = ax.twinx()
    ax2.plot(d["t"], d["omega"], "-", color="0.45", lw=1.0)
    ax2.set_ylabel("$\\omega$ / (rad/s)", fontsize=9.6); ax2.tick_params(labelsize=7.5)
    ax.set_ylim(0, 0.7); ax2.set_ylim(-0.35, 0.35)

    ax = axes[1, 1]
    ax.plot(d["t"], np.degrees(d["d_fl"]), "k-", lw=1.1, label="$\\delta_{FL}$")
    ax.plot(d["t"], np.degrees(d["d_fr"]), "--", color="0.4", lw=1.0, label="$\\delta_{FR}$")
    ax.set_xlabel("时间 / s", fontsize=9.6); ax.set_ylabel("前轮转角 / (°)", fontsize=9.6)
    ax.set_title("(d) 左右前轮目标转向角（直线扰动工况）", fontsize=10.8)
    ax.grid(True, ls=":"); ax.legend(fontsize=8.4); ax.tick_params(labelsize=7.5)

    fig.tight_layout()
    save(fig, "fig07_error_curves.png")


# ------------------------------------------------------------------ 图8 轮速时序
def fig_wheel_time():
    d = np.load(os.path.join(DATA, "exp_s_curve.npz"))
    fig, ax = plt.subplots(figsize=(6.30, 3.25))
    speeds = np.array([conv.wheel_speeds(v, w) for v, w in zip(d["v"], d["omega"])])
    labels = {"front_left": "左前", "front_right": "右前", "middle_left": "左中",
              "middle_right": "右中", "rear_left": "左后", "rear_right": "右后"}
    styles = ["-", "--", "-.", ":", (0, (5, 1)), (0, (1, 1))]
    for i, name in enumerate(P.wheel_order):
        ax.plot(d["t"], speeds[:, i], ls=styles[i], lw=1.1,
                color="k" if i % 2 == 0 else "0.45", label=labels[name])
    ax.set_xlabel("时间 / s"); ax.set_ylabel("车轮目标转速 / (rad/s)")
    ax.set_title("S 形轨迹跟踪过程中的六轮目标转速", fontsize=12.0)
    ax.grid(True, ls=":"); ax.legend(fontsize=8.6, ncol=3, loc="upper center",
                                     bbox_to_anchor=(0.5, -0.17), frameon=False,
                                     handlelength=2.6, columnspacing=2.2)
    fig.tight_layout()
    save(fig, "fig08_wheel_speed_time.png")


if __name__ == "__main__":
    fig_layout(); fig_ackermann(); fig_steering(); fig_paths()
    fig_wheel_speeds(); fig_experiments(); fig_errors(); fig_wheel_time()
