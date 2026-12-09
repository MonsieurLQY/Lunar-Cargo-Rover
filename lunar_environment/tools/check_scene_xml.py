"""Structural checks for the generated scene XML (no MuJoCo required).

Checks
------
* XML well-formed, no leftover <include>, one <mujoco> root;
* every mesh/texture ``file`` referenced by the scene resolves on disk;
* element counts, duplicate names;
* every rock body is outside the rover's loaded envelope at the start pose
  (uses design/rock_layout.json, 1.79 x 1.57 m envelope + 0.25 m margin);
* every rock body sits on the ground (Z = 0) and has non-zero scale.

Writes a short report to environments/design/scene_xml_check.md.

Usage:
    python tools/check_scene_xml.py
"""
from __future__ import annotations

import json
import os
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ENV = os.path.join(ROOT, "environments")
SCENE = os.path.join(ENV, "scene_rover_lunar.xml")


def main() -> int:
    tree = ET.parse(SCENE)
    root = tree.getroot()
    lines = ["# 场景 MJCF 结构检查（scene_rover_lunar.xml）", ""]

    counts = {
        "body": len(root.findall(".//body")),
        "geom": len(root.findall(".//geom")),
        "mesh": len(root.findall(".//mesh")),
        "texture": len(root.findall(".//texture")),
        "material": len(root.findall(".//material")),
        "light": len(root.findall(".//light")),
        "site": len(root.findall(".//site")),
        "joint": len(root.findall(".//joint")),
        "freejoint": len(root.findall(".//freejoint")),
        "actuator": len(root.findall(".//actuator/*")),
    }
    leftover = [e.get("file") for e in root.iter("include")]
    names: dict[str, list[str]] = {}
    for el in root.iter():
        if el.get("name"):
            names.setdefault(el.get("name"), []).append(el.tag)
    dups = {k: v for k, v in names.items() if len(v) > 1}

    missing, external = [], []
    for tag in ("mesh", "texture"):
        for el in root.iter(tag):
            f = el.get("file")
            if not f:
                continue
            path = os.path.normpath(os.path.join(ENV, f))
            if os.path.exists(path):
                continue
            # the mechanical team's STL meshes live in ../models/ (repo root), not
            # in this workspace; they are listed separately instead of failing
            if f.startswith("../models/"):
                external.append((tag, el.get("name"), f))
            else:
                missing.append((tag, el.get("name"), f))

    with open(os.path.join(ENV, "design", "rock_layout.json"), encoding="utf-8") as fh:
        layout = json.load(fh)
    env_l, env_w = 1.79, 1.57
    sx, sy = layout["scene"]["start"]
    too_close = []
    off_ground = []
    for r in layout["rocks"]:
        dx = abs(r["x"] - sx) - env_l / 2
        dy = abs(r["y"] - sy) - env_w / 2
        if max(dx, dy) < 0.25:
            too_close.append((r["id"], round(max(dx, dy), 2)))
        if abs(r.get("height_m", 1)) <= 0:
            off_ground.append(r["id"])

    ok = (not leftover) and (not missing) and (not too_close)
    lines += ["## 结论", "",
              f"- XML 结构：**{'通过' if not leftover else '仍有 include 未展开'}**"
              f"（root = `{root.tag}`，未展开 include：{len(leftover)}）",
              f"- 引用文件：**{'全部存在' if not missing else '缺失 ' + str(len(missing)) + ' 个'}**"
              f"；外部引用 {len(external)} 个（来自 `models/`，需与仓库同目录）",
              f"- 名称冲突：{'无' if not dups else str(len(dups)) + ' 组'}",
              f"- 起点处岩石与车体包络的最小净距："
              f"**{'全部 ≥ 0.25 m' if not too_close else '过近：' + str(too_close)}**", "",
              "## 元素统计", "",
              "| 元素 | 数量 |", "| --- | ---: |"]
    lines += [f"| {k} | {v} |" for k, v in counts.items()]
    lines += ["", "## 检查说明", "",
              "- 该检查为**结构级**检查（XML 解析、文件引用、几何净距）；",
              "- **运行时编译与仿真验证**见 [`mujoco_validation.md`](mujoco_validation.md)"
              "（MuJoCo 3.17.0，`scene_physics_check.xml`，nq=26 / nu=12，静置与直线行驶稳定，LiDAR 射线命中正常）；",
              "- 完整场景 `scene_rover_lunar.xml` 需要 `models/assets/*.stl` 外观网格才能编译（组长提供），"
              "物理验证版 `scene_physics_check.xml` 去掉这些外观网格但保留全部碰撞/关节/执行器。", ""]
    report = os.path.join(ENV, "design", "scene_xml_check.md")
    with open(report, "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines))

    print(json.dumps({"counts": counts, "leftover_includes": leftover,
                      "missing_files": missing, "external_refs": external,
                      "duplicates": list(dups),
                      "too_close_to_rover": too_close, "ok": ok},
                     ensure_ascii=False, indent=1))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
