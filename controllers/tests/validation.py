# -*- coding: utf-8 -*-
"""独立验证脚本：生成测试轨迹、校验运动学模型与底层指令转换、运行跟踪实验。

运行： python controllers/tests/validation.py
输出： controllers/tests/data/*.csv, controllers/tests/results.json
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from ackermann import AckermannConverter
from kinematics import UnicycleKinematics, VehicleParams, wrap_to_pi
from reference_path import PathTracker, ReferencePath
from sim_2d import KinematicSimulator, ReferenceDriver

DATA = os.path.join(HERE, "data")
os.makedirs(DATA, exist_ok=True)

P = VehicleParams()
model = UnicycleKinematics(P)
conv = AckermannConverter(P)
results = {}

# ---------------------------------------------------------------- 1. 参数
results["params"] = {
    "r": P.wheel_radius, "B": P.track_width, "L1": P.L1, "L2": P.L2,
    "L": P.wheelbase, "max_steer_deg": math.degrees(P.max_steer),
    "max_steer_rate_deg": math.degrees(P.max_steer_rate),
    "kappa_max": P.max_curvature,
    "R_min": 1.0 / P.max_curvature,
    "half_track": P.half_track,
}
print("L = %.4f m, kappa_max = %.5f 1/m, R_min = %.4f m"
      % (P.wheelbase, P.max_curvature, 1.0 / P.max_curvature))

# ---------------------------------------------------------------- 2. 测试轨迹
paths = {
    "straight": ReferencePath.straight(length=20.0, ds=0.05),
    "circular": ReferencePath.circular_arc(radius=4.0, sweep_deg=180.0,
                                           ds=0.05, turn=+1),
    "s_curve": ReferencePath.s_curve(radius=4.0, straight_len=2.0,
                                     blend_len=2.5, hold_len=3.0, ds=0.05),
}
summary = {}
for name, pth in paths.items():
    pth.save_csv(os.path.join(DATA, name + "_path.csv"))
    kappa = np.array([pth.curvature_at(i) for i in range(len(pth.points))])
    summary[name] = {"N": int(len(pth.points)), "length": pth.length,
                     "kappa_max": float(np.max(np.abs(kappa))),
                     "ds_mean": float(np.mean(pth.seg_len))}
    print("%-9s N=%4d  L=%7.3f m  kappa_max=%.4f"
          % (name, len(pth.points), pth.length, np.max(np.abs(kappa))))
results["paths"] = summary

# ---------------------------------------------------------------- 3. 积分器一致性
st = np.array([0.0, 0.0, 0.0])
v, w, T = 0.5, 0.3, 0.1
e = model.step_euler(st, (v, w), T)
r4 = model.step_rk4(st, (v, w), T)
arc = model.step_arc(st, (v, w), T)
results["integrator"] = {
    "exact": arc.tolist(),
    "euler": e.tolist(), "euler_err": float(np.linalg.norm(e - arc)),
    "rk4": r4.tolist(), "rk4_err": float(np.linalg.norm(r4 - arc)),
}
print("积分器误差: Euler %.4e m, RK4 %.4e m"
      % (results["integrator"]["euler_err"], results["integrator"]["rk4_err"]))

# ---------------------------------------------------------------- 4. 指令往返一致性
rt = []
for (v, w) in [(0.5, 0.0), (0.5, 0.15), (0.5, -0.15), (0.3, 0.2), (1.0, 0.05)]:
    d = conv.steering_angles(v, w)
    s = conv.wheel_speeds(v, w, d)
    v2, w2 = conv.inverse(s, d)
    rt.append({"v": v, "omega": w, "d_fl_deg": math.degrees(d[0]),
               "d_fr_deg": math.degrees(d[1]),
               "v_hat": v2, "omega_hat": w2,
               "dv": v2 - v, "domega": w2 - w})
results["round_trip"] = rt

# ---------------------------------------------------------------- 5. 阿克曼转向角随 omega 变化
sweep = []
for w in np.linspace(-0.6, 0.6, 121):
    d = conv.steering_angles(0.5, w)
    sweep.append({"omega": float(w), "d_fl": float(d[0]), "d_fr": float(d[1])})
results["steering_sweep_v05"] = sweep

# 转向角随速度变化（保持曲率 0.25 1/m）
sweep_v = []
for v in np.linspace(0.05, 1.0, 40):
    d = conv.steering_angles(v, v * 0.25)
    sweep_v.append({"v": float(v), "d_fl": float(d[0]), "d_fr": float(d[1])})
results["steering_sweep_kappa025"] = sweep_v

# ---------------------------------------------------------------- 6. 轮速测试
def wheel_table(v, w):
    d = conv.steering_angles(v, w)
    s = conv.wheel_speeds(v, w, d)
    return {"v": v, "omega": w,
            "d_fl_deg": math.degrees(d[0]), "d_fr_deg": math.degrees(d[1]),
            "speeds": {k: float(s[i]) for i, k in enumerate(P.wheel_order)},
            "linear": {k: float(s[i] * P.wheel_radius)
                       for i, k in enumerate(P.wheel_order)},
            "yaw_rate_check": float((s[3] - s[2]) * P.wheel_radius / P.track_width)}

wheel_cases = {
    "straight": wheel_table(0.5, 0.0),
    "left_k02": wheel_table(0.5, 0.1),     # kappa = 0.2 1/m, R = 5 m
    "right_k02": wheel_table(0.5, -0.1),
    "left_kmax": wheel_table(0.5, 0.5 * P.max_curvature),
}
results["wheel"] = wheel_cases

# 轮速随曲率变化
wheel_sweep = []
for k in np.linspace(-P.max_curvature, P.max_curvature, 121):
    v = 0.5
    w = v * k
    d = conv.steering_angles(v, w)
    s = conv.wheel_speeds(v, w, d)
    wheel_sweep.append({"kappa": float(k), **{name: float(s[i])
                                              for i, name in enumerate(P.wheel_order)}})
results["wheel_sweep"] = wheel_sweep

# 限幅检查
lim = conv.convert(1.5, 0.0, rate_limit=False, dt=0.1)
lim2 = conv.convert(0.5, 2.0, rate_limit=False, dt=0.1)
lim3 = conv.convert(0.0, 0.3, rate_limit=False, dt=0.1)
results["limits"] = {
    "v_over": {"v_cmd": 1.5, "v_out": lim.v, "limited": lim.limited,
               "reason": lim.reason,
               "vmax_wheel": float(np.max(np.abs(lim.wheel_speeds)))},
    "kappa_over": {"omega_cmd": 2.0, "v": 0.5, "omega_out": lim2.omega,
                   "kappa_out": lim2.omega / lim2.v, "limited": lim2.limited,
                   "reason": lim2.reason},
    "zero_speed": {"omega_cmd": 0.3, "speeds_max": float(np.max(np.abs(lim3.wheel_speeds))),
                   "limited": lim3.limited, "reason": lim3.reason},
}

# ---------------------------------------------------------------- 7. 跟踪实验
def run_experiment(path: ReferencePath, state0, T_end=60.0, v_ref=0.5,
                   disturb=None, label=""):
    conv._delta_prev = conv.steering_angles(v_ref, 0.0)
    sim = KinematicSimulator(P, dt=1e-3, state=state0)
    tracker = PathTracker(path)
    driver = ReferenceDriver(P, v_ref=v_ref)
    dtc = 0.1
    rec = {"t": [], "e_y": [], "e_psi": [], "v": [], "omega": [],
           "s": [], "d_fl": [], "d_fr": [], "x": [], "y": [], "yaw": []}
    t = 0.0
    while t < T_end:
        if disturb and abs(t - disturb[0]) < 1e-9:
            sim.state[1] += disturb[1]
            sim.state[2] += disturb[2]
        x, y, psi = sim.state
        info = tracker.update((x, y), psi)
        idx = min(info["index"] + int(0.6 / 0.05), len(path.points) - 2)
        kappa = path.curvature_at(idx)
        v, w = driver.compute(info, kappa)
        if tracker.done:
            sim.step_velocity(0.0, 0.0, dtc, log=False)
            break
        sim.step_velocity(v, w, dtc, log=False)
        t += dtc
        rec["t"].append(t); rec["e_y"].append(info["e_y"])
        rec["e_psi"].append(info["e_psi"]); rec["v"].append(v)
        rec["omega"].append(w); rec["s"].append(info["s"])
        d = conv.steering_angles(v, w)
        rec["d_fl"].append(d[0]); rec["d_fr"].append(d[1])
        rec["x"].append(x); rec["y"].append(y); rec["yaw"].append(psi)
    rec = {k: np.array(v) for k, v in rec.items()}
    ey, ep = np.abs(rec["e_y"]), np.abs(rec["e_psi"])
    # 回轨判定：横向误差 <0.1 m 且航向误差 <5°，并连续保持 1 s
    ok = (ey < 0.1) & (ep < math.radians(5))
    hold = 10
    settle = None
    t_start = disturb[0] if disturb else 0.0
    for i in range(len(ok) - hold):
        if rec["t"][i] < t_start:
            continue
        if ok[i:i + hold].all():
            settle = float(rec["t"][i])
            break
    m3 = rec["t"] > 3.0
    mlast = rec["t"] > rec["t"][-1] - 3.0
    stats = {
        "label": label,
        "e_y_peak": float(ey.max()),
        "e_y_max_after3s": float(ey[m3].max()) if m3.any() else None,
        "e_y_ss": float(ey[mlast].mean()),
        "e_psi_ss_deg": float(np.degrees(ep[mlast].mean())),
        "e_psi_peak_deg": float(np.degrees(ep.max())),
        "e_y_final": float(rec["e_y"][-1]),
        "settle_time": settle,
        "v_mean": float(np.mean(rec["v"])),
        "omega_max": float(np.max(np.abs(rec["omega"]))),
        "duration": float(rec["t"][-1]),
        "dist_final": float(np.hypot(rec["x"][-1] - path.points[-1, 0],
                                     rec["y"][-1] - path.points[-1, 1])),
    }
    return rec, stats


exp = {}
rec, s1 = run_experiment(paths["straight"], (0.0, -0.5, 0.0), label="直线-右偏0.5m")
exp["straight_ey"] = s1
np.savez(os.path.join(DATA, "exp_straight_ey.npz"), **rec)

rec, s2 = run_experiment(paths["straight"], (0.0, 0.0, math.radians(15)),
                         label="直线-航向偏差15deg")
exp["straight_epsi"] = s2
np.savez(os.path.join(DATA, "exp_straight_epsi.npz"), **rec)

rec, s3 = run_experiment(paths["circular"], (0.0, -0.3, 0.0), label="圆弧-横向偏差0.3m")
exp["circular"] = s3
np.savez(os.path.join(DATA, "exp_circular.npz"), **rec)

rec, s4 = run_experiment(paths["s_curve"], (0.0, 0.2, math.radians(-8)),
                         label="S形-联合偏差")
exp["s_curve"] = s4
np.savez(os.path.join(DATA, "exp_s_curve.npz"), **rec)

rec, s5 = run_experiment(paths["straight"], (0.0, 0.0, 0.0),
                         disturb=(5.0, 0.4, math.radians(10)),
                         label="直线-行驶中扰动")
exp["disturb"] = s5
np.savez(os.path.join(DATA, "exp_disturb.npz"), **rec)

results["experiments"] = exp
for k, v_ in exp.items():
    print(k, v_)

with open(os.path.join(HERE, "results.json"), "w", encoding="utf-8") as f:
    json.dump(results, f, ensure_ascii=False, indent=2)
print("saved results.json")
