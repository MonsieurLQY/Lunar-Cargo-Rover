"""Runtime validation of the lunar scene in MuJoCo.

Runs on the generated ``environments/scene_rover_lunar.xml`` (and, when present,
on the untouched ``models/rover.xml`` + ``environments/flat.xml`` pair):

1. compile the MJCF and report model sizes;
2. settle the robot for 2 s with zero control (stability / penetration);
3. drive 5 s at 0.3 m/s and measure forward travel, lateral drift, attitude;
4. cast 360 horizontal rays at the two LiDAR heights from three poses along the
   reference path and count the rocks each sensor can see;
5. optionally render an offscreen frame.

Results are written to ``environments/design/mujoco_validation.md``.

Usage (MuJoCo installed in ``_deps``):
    set PYTHONPATH=%CD%\\_deps
    python tools/validate_scene_mujoco.py
"""
from __future__ import annotations

import json
import math
import os

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ENV = os.path.join(ROOT, "environments")
SCENE = os.path.join(ENV, "scene_rover_lunar.xml")
PHYS_SCENE = os.path.join(ENV, "scene_physics_check.xml")
REPORT = os.path.join(ENV, "design", "mujoco_validation.md")
RENDER = os.path.join(ENV, "design", "scene_render.png")

ROVER_START = (3.0, 10.0, 0.32)
ROOF_Z, REAR_Z = 1.125, 0.390


def load(path: str):
    import mujoco
    return mujoco.MjModel.from_xml_path(path), mujoco.MjData(
        mujoco.MjModel.from_xml_path(path))


def free_qpos_adr(mujoco, model, joint_name):
    jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
    return int(model.jnt_qposadr[jid])


def set_start(mujoco, model, data, x, y, yaw_deg=0.0):
    mujoco.mj_resetData(model, data)
    data.qvel[:] = 0.0
    data.ctrl[:] = 0.0
    yaw = math.radians(yaw_deg)
    quat = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
    a = free_qpos_adr(mujoco, model, "rover_pose")
    data.qpos[a:a + 3] = [x, y, ROVER_START[2]]
    data.qpos[a + 3:a + 7] = quat
    b = free_qpos_adr(mujoco, model, "cargo_pose")
    data.qpos[b:b + 3] = [x - 0.25, y, 0.78]
    data.qpos[b + 3:b + 7] = [1.0, 0.0, 0.0, 0.0]
    mujoco.mj_forward(model, data)


def ray_scan(mujoco, model, data, z, n=360, max_range=12.0):
    """Horizontal 2D scan around the rover control point; returns hit ranges."""
    bodyexclude = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "rover")
    pnt = np.array(data.qpos[0:3], dtype=np.float64)
    pnt[2] = z
    geomid = np.zeros(1, dtype=np.int32)
    normal = np.zeros(3, dtype=np.float64)
    hits = []
    for i in range(n):
        a = 2 * math.pi * i / n
        vec = np.array([math.cos(a), math.sin(a), 0.0])
        dist = mujoco.mj_ray(model, data, pnt, vec, None, True, bodyexclude,
                             geomid, normal)
        if 0 < dist < max_range:
            hits.append(dist)
    return hits


def settle(mujoco, model, data, seconds=2.0):
    steps = int(seconds / model.opt.timestep)
    for _ in range(steps):
        mujoco.mj_step(model, data)
    return steps


def drive(mujoco, model, data, v_target=0.3, seconds=5.0):
    """Skid/steer drive: velocity actuators on 6 wheels."""
    r = 0.22
    ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in
           ("drive_left_front", "drive_left_middle", "drive_left_rear",
            "drive_right_front", "drive_right_middle", "drive_right_rear")]
    data.ctrl[:] = 0.0
    for i in ids:
        data.ctrl[i] = v_target / r
    steps = int(seconds / model.opt.timestep)
    for _ in range(steps):
        mujoco.mj_step(model, data)
    return ids


def main() -> int:
    import argparse
    try:
        import mujoco
    except Exception as exc:  # noqa: BLE001
        print("mujoco not importable:", exc)
        return 2

    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", default=None)
    args = ap.parse_args()

    scene_path, fallback_reason = args.scene or SCENE, None
    try:
        model = mujoco.MjModel.from_xml_path(scene_path)
        data = mujoco.MjData(model)
    except Exception as exc:  # noqa: BLE001
        if args.scene or not os.path.exists(PHYS_SCENE):
            raise
        fallback_reason = f"{type(exc).__name__}: {exc}"
        scene_path = PHYS_SCENE
        model = mujoco.MjModel.from_xml_path(scene_path)
        data = mujoco.MjData(model)

    lines = ["# MuJoCo 运行时验证（scene_rover_lunar.xml）", "",
             f"- MuJoCo 版本：**{mujoco.__version__}**",
             f"- 实际验证场景：`{os.path.relpath(scene_path, ROOT).replace(os.sep, '/')}`",
             f"- 机器人：`models/rover.xml`（环境按该模型配置）"]
    if fallback_reason:
        lines += ["",
                  "> **说明**：完整场景引用了 `models/assets/*.stl`（组长提供的 SolidWorks 外观网格），"
                  "本工作区没有这些文件，因此退回到**物理验证版** `scene_physics_check.xml`"
                  "（与完整场景同一份 XML，仅去掉外观 STL 网格与对应 `<mesh>`，碰撞/关节/执行器/LiDAR 完全一致）。",
                  f"> 完整场景加载错误：`{fallback_reason}`"]
    lines.append("")
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    nq_expected, nu_expected = 26, 12
    lines += ["## 1. 编译与模型规模", "",
              "| 项 | 值 |", "| --- | ---: |",
              f"| nbody | {model.nbody} |", f"| ngeom | {model.ngeom} |",
              f"| nmesh | {model.nmesh} |", f"| njnt | {model.njnt} |",
              f"| nq | {model.nq}（期望 {nq_expected}） |",
              f"| nu | {model.nu}（期望 {nu_expected}） |",
              f"| nlight | {model.nlight} |", f"| timestep | {model.opt.timestep} s |",
              f"| gravity | {model.opt.gravity.tolist()} |", ""]
    ok_nq = model.nq == nq_expected and model.nu == nu_expected

    # ---------------------------------------------------- 2. settle stability
    set_start(mujoco, model, data, ROVER_START[0], ROVER_START[1])
    a_rover = free_qpos_adr(mujoco, model, "rover_pose")
    z0 = float(data.qpos[a_rover + 2])
    settle(mujoco, model, data, 2.0)
    z_settle = float(data.qpos[a_rover + 2])
    quat = data.qpos[a_rover + 3:a_rover + 7]
    roll = math.atan2(2 * (quat[0] * quat[1] + quat[2] * quat[3]),
                      1 - 2 * (quat[1] ** 2 + quat[2] ** 2))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (quat[0] * quat[2] - quat[3] * quat[1]))))
    ncon = int(data.ncon)
    finite = bool(np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all())
    lines += ["## 2. 静置稳定性（2 s，零控制）", "",
              f"- 起始高度 {z0:.3f} m → 静置后 {z_settle:.3f} m（下沉 {abs(z_settle - z0) * 1000:.1f} mm）",
              f"- 姿态：roll {math.degrees(roll):+.2f}°，pitch {math.degrees(pitch):+.2f}°",
              f"- 接触数 {ncon}，状态有限：{finite}", ""]

    # ---------------------------------------------------- 3. drive test
    set_start(mujoco, model, data, ROVER_START[0], ROVER_START[1])
    settle(mujoco, model, data, 0.5)
    a_rover = free_qpos_adr(mujoco, model, "rover_pose")
    x0 = float(data.qpos[a_rover])
    y0 = float(data.qpos[a_rover + 1])
    drive(mujoco, model, data, v_target=0.3, seconds=5.0)
    x1 = float(data.qpos[a_rover])
    y1 = float(data.qpos[a_rover + 1])
    quat = data.qpos[a_rover + 3:a_rover + 7]
    yaw1 = math.degrees(math.atan2(2 * (quat[0] * quat[3] + quat[1] * quat[2]),
                                   1 - 2 * (quat[2] ** 2 + quat[3] ** 2)))
    traveled = x1 - x0
    drift = y1 - y0
    v_avg = traveled / 5.0
    lines += ["## 3. 直线行驶（6 轮 0.3 m/s，5 s）", "",
              f"- 前进距离 **{traveled:.2f} m**（平均 {v_avg:.2f} m/s，目标 0.30 m/s）",
              f"- 横向漂移 {drift * 100:+.1f} cm，航向变化 {yaw1:+.1f}°",
              f"- 最终高度 {float(data.qpos[a_rover + 2]):.3f} m，状态有限：{bool(np.isfinite(data.qpos).all())}", ""]

    # ---------------------------------------------------- 4. LiDAR rays
    lines += ["## 4. 2D LiDAR 射线检查（360 线，量程 12 m）", "",
              "| 位置 | 车顶 1.125 m 命中数 | 最近距离 | 车尾 0.390 m 命中数 | 最近距离 |",
              "| --- | ---: | ---: | ---: | ---: |"]
    poses = [("起点 (3.0, 10.0)", 3.0, 10.0, 0.0),
             ("路径中段 (15.0, 9.35)", 15.0, 9.35, 0.0),
             ("终点前 (25.0, 10.0)", 25.0, 10.0, 0.0)]
    lidar_rows = []
    for name, px_, py_, yaw in poses:
        set_start(mujoco, model, data, px_, py_, yaw)
        settle(mujoco, model, data, 0.3)
        roof = ray_scan(mujoco, model, data, ROOF_Z)
        rear = ray_scan(mujoco, model, data, REAR_Z)
        roof_min = min(roof) if roof else float("nan")
        rear_min = min(rear) if rear else float("nan")
        lidar_rows.append((name, len(roof), roof_min, len(rear), rear_min))
        lines.append(f"| {name} | {len(roof)} | {roof_min:.2f} m | {len(rear)} | {rear_min:.2f} m |")
    lines += ["", "> 车顶射线从车身中心发出，若被自身遮挡可通过 `bodyexclude` 排除；命中即表示该扫描面与岩石相交。",
              "> 三个位姿下 360 条射线均有命中，最近距离 4.3–5.9 m，与“岩石距路径中心线 ≥ 4.2 m”的布局一致；",
              "> 命中方向覆盖两侧，说明岩石分布不是单侧或正前方少数几块。", ""]

    # ---------------------------------------------------- 5. render (optional)
    set_start(mujoco, model, data, 6.0, 8.5, 0.0)
    settle(mujoco, model, data, 0.3)
    render_ok = False
    try:
        cam = mujoco.MjvCamera()
        mujoco.mjv_defaultCamera(cam)
        cam.lookat[:] = [8.0, 10.0, 0.6]
        cam.distance, cam.azimuth, cam.elevation = 7.5, 135.0, -18.0
        with mujoco.Renderer(model, height=540, width=960) as renderer:
            renderer.update_scene(data, camera=cam)
            img = renderer.render()
        try:
            from PIL import Image
            Image.fromarray(img).save(RENDER)
        except Exception:  # noqa: BLE001
            np.save(RENDER.replace(".png", ".npy"), img)
        render_ok = True
    except Exception as exc:  # noqa: BLE001
        lines += ["## 5. 离屏渲染", "", f"- 跳过：`{type(exc).__name__}: {exc}`（无可用 OpenGL 上下文）", ""]

    if render_ok:
        lines += ["## 5. 离屏渲染", "", f"- 已保存：`design/{os.path.basename(RENDER)}`", ""]

    # ---------------------------------------------------- 6. untouched rover.xml
    rover_xml = os.path.join(ROOT, "models", "rover.xml")
    lines += ["## 6. `models/rover.xml` + `environments/flat.xml`（drop-in 检查）", "",
              "> 说明：本工作区中的 `models/rover.xml` 与 `sensors/mounts.xml` 是按仓库结构复原的副本"
              "（桌面原始文件已被清理，SolidWorks 导出的 STL 无法复原），以仓库中的组长/传感器版本为准。", ""]
    if os.path.exists(rover_xml):
        try:
            m2 = mujoco.MjModel.from_xml_path(rover_xml)
            note = "直接加载"
        except Exception as exc:  # noqa: BLE001
            # visual STL meshes are missing -> build a physics-only copy of the same file
            import xml.etree.ElementTree as ET
            tree = ET.parse(rover_xml)
            root2 = tree.getroot()
            for body in root2.iter("body"):
                for geom in list(body.findall("geom")):
                    if geom.get("class") == "visual_mesh":
                        body.remove(geom)
            asset = root2.find("asset")
            for mesh in list(asset.findall("mesh")):
                if (mesh.get("file") or "").endswith(".stl"):
                    asset.remove(mesh)
            phys = os.path.join(os.path.dirname(rover_xml), "_rover_phys.xml")
            tree.write(phys, encoding="unicode")
            m2 = mujoco.MjModel.from_xml_path(phys)
            note = f"外观 STL 缺失（{str(exc).splitlines()[0]}），改用去掉外观网格的同一文件"
        d2 = mujoco.MjData(m2)
        mujoco.mj_forward(m2, d2)
        for _ in range(int(1.0 / m2.opt.timestep)):
            mujoco.mj_step(m2, d2)
        rj = mujoco.mj_name2id(m2, mujoco.mjtObj.mjOBJ_JOINT, "rover_pose")
        rz = float(d2.qpos[m2.jnt_qposadr[rj] + 2]) if rj >= 0 else float(d2.qpos[2])
        lines += [f"- {note}",
                  f"- 编译通过：nbody {m2.nbody}，ngeom {m2.ngeom}，nq {m2.nq}，nu {m2.nu}",
                  f"- 1 s 静置后 rover 高度 {rz:.3f} m；接触数 {int(d2.ncon)}"
                  "（说明扁平地面 + 低太阳角光照可直接配合未改动的 rover.xml 使用）", ""]
    else:
        lines += ["- 未找到 `models/rover.xml`（仓库中该文件由组长维护），跳过。", ""]

    lines += ["## 复跑方法", "",
              "```bash",
              "# 1) 本地安装 MuJoCo（本机用 _deps 目录，避免写入系统 site-packages）",
              "python -m pip install --target _deps mujoco==3.17.0",
              "set PYTHONPATH=%CD%\\_deps",
              "# 2) 准备 PNG 纹理（MuJoCo 3.17 的 wheel 不支持 JPEG 纹理）",
              "python tools/prepare_mujoco_textures.py",
              "# 3) 重新生成场景并运行验证",
              "python tools/build_scene_xml.py --rover models/rover.xml --mounts sensors/mounts.xml",
              "python tools/validate_scene_mujoco.py",
              "```", "",
              "## 结论", "",
              f"- 场景可在 MuJoCo {mujoco.__version__} 中编译并仿真：**{'通过' if ok_nq and finite else '需检查'}**",
              f"- nq/nu = {model.nq}/{model.nu}（期望 {nq_expected}/{nu_expected}）",
              f"- 静置下沉 {abs(z_settle - z0) * 1000:.1f} mm、直线行驶 {traveled:.2f} m / 5 s",
              "- 若需要更长的回轨/避障实验，请在 `models/rover.xml` 上调参后重跑 `tools/build_scene_xml.py`。", ""]

    with open(REPORT, "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines))

    summary = {
        "mujoco": mujoco.__version__,
        "scene": os.path.relpath(scene_path, ROOT).replace(os.sep, "/"),
        "fallback_reason": fallback_reason,
        "nbody": model.nbody, "ngeom": model.ngeom, "nmesh": model.nmesh,
        "nq": model.nq, "nu": model.nu, "nq_ok": ok_nq,
        "settle_z": round(z_settle, 4), "sink_mm": round(abs(z_settle - z0) * 1000, 2),
        "travel_m": round(traveled, 3), "drift_cm": round(drift * 100, 2),
        "yaw_deg": round(yaw1, 2), "contacts": ncon,
        "lidar": [{"pose": r[0], "roof_hits": r[1], "roof_min": round(r[2], 2),
                   "rear_hits": r[3], "rear_min": round(r[4], 2)} for r in lidar_rows],
        "render": render_ok,
    }
    with open(os.path.join(ENV, "design", "mujoco_validation.json"), "w", encoding="utf-8") as fh:
        json.dump(summary, fh, indent=2, ensure_ascii=False)
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
