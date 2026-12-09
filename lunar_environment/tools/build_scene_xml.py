"""Build the standalone lunar scene MJCF that combines the mechanical rover with
this week's environment assets.

Inputs
------
* ``--rover``   ``models/rover.xml``        (mechanical model, includes ../environments/flat.xml
                                             and ../sensors/mounts.xml)
* ``--mounts``  ``sensors/mounts.xml``      (sensor sites, inlined so the scene is standalone)
* ``--layout``  ``environments/design/rock_layout.json``
* ``environments/assets/``                  (rock meshes, textures)

Outputs
-------
* ``environments/scene_rover_lunar.xml``  standalone scene: rover + sensor sites + flat ground
  + 44 rocks from the layout + low sun + black sky + lunar regolith material
* ``environments/rocks.xml``              optional worldbody fragment with only the rocks,
  for teams that prefer to keep rover.xml untouched beyond the asset block

The scene is validated with MuJoCo when the ``mujoco`` package is importable
(compile check, nq/ngeom report, a 1 s settle run, and a 2D ray check of the
1.125 m roof scan plane).

Usage:
    python tools/build_scene_xml.py --rover <path>/rover.xml --mounts <path>/mounts.xml
"""
from __future__ import annotations

import argparse
import json
import os
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ENV = os.path.join(ROOT, "environments")
LAYOUT = os.path.join(ENV, "design", "rock_layout.json")
SCENE_OUT = os.path.join(ENV, "scene_rover_lunar.xml")
ROCKS_OUT = os.path.join(ENV, "rocks.xml")

LUNAR_TEXTURE = "lunar_ground_02_diff_2k.jpg"
ROCK_TEXTURES = {f"rock_{i:02d}": f"rock_{i:02d}_diff.jpg" for i in range(1, 8)}

HEADER = """<!--
  月面货运机器人仿真场景（环境 + 机器人）—— 自动生成，请勿手改
  由 tools/build_scene_xml.py 合并：
    · models/rover.xml         机械结构、关节、执行器（组长维护）
    · sensors/mounts.xml       传感器 site（传感器负责人维护）
    · environments/flat.xml    水平月面 + 低太阳角平行光
    · design/rock_layout.json  44 块岩石的位置/朝向/缩放（环境负责人维护）
  重新生成：见 tools/build_scene_xml.py 顶部说明（不要手改本文件）
-->
"""


def parse(path: str) -> ET.Element:
    return ET.parse(path).getroot()


def inner_children(path: str) -> list[ET.Element]:
    """Children of a <mujocoinclude> fragment."""
    root = parse(path)
    return [child for child in list(root)]


def find_include(parent: ET.Element, needle: str) -> ET.Element | None:
    for el in parent.iter("include"):
        if needle in (el.get("file") or ""):
            return el
    return None


def build_asset_children(rover_root: ET.Element) -> None:
    asset = rover_root.find("asset")
    # drop the placeholder checker texture/material, reuse the name "regolith"
    for tag in ("texture", "material"):
        for el in list(asset.findall(tag)):
            if el.get("name") in ("lunar_ground", "regolith"):
                asset.remove(el)

    ET.SubElement(asset, "texture", {
        "name": "regolith_tex", "type": "2d", "file": f"assets/textures/{LUNAR_TEXTURE}"})
    ET.SubElement(asset, "material", {
        "name": "regolith", "texture": "regolith_tex", "texrepeat": "8 6", "texuniform": "false",
        "reflectance": "0.03", "specular": "0.02", "shininess": "0.02"})
    ET.SubElement(asset, "texture", {
        "name": "sky", "type": "skybox", "builtin": "flat", "rgb1": "0 0 0",
        "rgb2": "0 0 0", "width": "16", "height": "16"})

    for key, tex in ROCK_TEXTURES.items():
        ET.SubElement(asset, "mesh", {"name": key, "file": f"assets/meshes/{key}.obj"})
        ET.SubElement(asset, "texture", {
            "name": f"{key}_tex", "type": "2d", "file": f"assets/meshes/textures/{tex}"})
        ET.SubElement(asset, "material", {
            "name": f"{key}_mat", "texture": f"{key}_tex", "specular": "0.03",
            "shininess": "0.03", "reflectance": "0.0"})


def build_visual(rover_root: ET.Element) -> None:
    visual = rover_root.find("visual")
    if visual is None:
        visual = ET.SubElement(rover_root, "visual")
    # keep MJCF element order: global, quality, headlight, rgba
    ET.SubElement(visual, "quality", {"shadowsize": "4096"})
    ET.SubElement(visual, "headlight", {
        "diffuse": "0.18 0.18 0.18", "ambient": "0.07 0.07 0.07",
        "specular": "0.05 0.05 0.05"})
    ET.SubElement(visual, "rgba", {"haze": "0 0 0 1"})


def rock_bodies(layout: dict) -> list[ET.Element]:
    bodies = []
    for r in layout["rocks"]:
        body = ET.Element("body", {
            "name": f"rock_{r['id']}", "pos": f"{r['x']} {r['y']} 0",
            "euler": f"0 0 {r['yaw_deg']}"})
        ET.SubElement(body, "geom", {
            "name": f"col_{r['id']}", "type": "mesh", "mesh": r["mesh"],
            "material": f"{r['mesh']}_mat",
            "scale": f"{r['sx']} {r['sy']} {r['sz']}",
            "friction": "0.9 0.005 0.0001", "contype": "1", "conaffinity": "1",
            "group": "2"})
        bodies.append(body)
    return bodies


def write_fragment(path: str, bodies: list[ET.Element], layout: dict) -> None:
    lines = ["<mujocoinclude>",
             "  <!-- 44 块岩石（design/rock_layout.json 生成）——"
             " 需在 rover.xml 的 <asset> 中加入 rock_01..07 的 mesh/texture/material -->"]
    for b in bodies:
        g = b.find("geom")
        lines.append(
            f'  <body name="{b.get("name")}" pos="{b.get("pos")}" euler="{b.get("euler")}">'
            f'<geom name="{g.get("name")}" type="mesh" mesh="{g.get("mesh")}" '
            f'material="{g.get("material")}" scale="{g.get("scale")}" '
            f'friction="0.9 0.005 0.0001" contype="1" conaffinity="1" group="2"/></body>')
    lines += [f"  <!-- 车顶 1.125 m 可探测 {layout['lidar_features']['roof_1p125m']} 块，"
              f"车尾 0.390 m 可探测 {layout['lidar_features']['rear_0p39m']} 块 -->",
              "</mujocoinclude>", ""]
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--rover", required=True, help="models/rover.xml")
    ap.add_argument("--mounts", required=True, help="sensors/mounts.xml")
    ap.add_argument("--flat", default=os.path.join(ENV, "flat.xml"))
    ap.add_argument("--layout", default=LAYOUT)
    ap.add_argument("--out", default=SCENE_OUT)
    args = ap.parse_args()

    with open(args.layout, encoding="utf-8") as fh:
        layout = json.load(fh)

    root = parse(args.rover)
    compiler = root.find("compiler")
    # explicit repo-relative paths instead of meshdir/texturedir: the rover STLs
    # stay in ../models/assets (owned by the mechanical team), our rocks live in
    # environments/assets/meshes
    for mesh in root.find("asset").findall("mesh"):
        f = mesh.get("file") or ""
        if f.startswith("assets/") and not f.startswith("assets/meshes/"):
            mesh.set("file", f"../models/{f}")
    if compiler.get("angle") is None:
        compiler.set("angle", "degree")

    build_asset_children(root)
    build_visual(root)
    bodies = rock_bodies(layout)
    write_fragment(ROCKS_OUT, bodies, layout)

    # --- inline sensors/mounts.xml inside the rover body -------------------
    mounts = inner_children(args.mounts)
    inc = find_include(root, "mounts.xml")
    if inc is not None:
        parent = next(p for p in root.iter() if inc in list(p))
        idx = list(parent).index(inc)
        parent.remove(inc)
        for k, el in enumerate(mounts):
            parent.insert(idx + k, el)

    # --- inline flat.xml (ground + sun) and append the rocks --------------
    flat = inner_children(args.flat)
    inc = find_include(root, "flat.xml")
    worldbody = root.find("worldbody")
    if inc is not None:
        parent = next(p for p in root.iter() if inc in list(p))
        idx = list(parent).index(inc)
        parent.remove(inc)
        for k, el in enumerate(flat):
            parent.insert(idx + k, el)
        idx += len(flat)
    else:
        parent, idx = worldbody, len(list(worldbody))
    for k, el in enumerate(bodies):
        parent.insert(idx + k, el)

    ET.indent(root, space="  ")
    xml = HEADER + ET.tostring(root, encoding="unicode")
    with open(args.out, "w", encoding="utf-8") as fh:
        fh.write(xml + "\n")
    n_rocks = len(bodies)
    print(f"wrote {os.path.relpath(args.out, ROOT)} ({n_rocks} rocks, "
          f"{os.path.getsize(args.out)/1024:.0f} KB)")

    # --- optional MuJoCo validation ---------------------------------------
    try:
        import mujoco
        import numpy as np
    except Exception as exc:  # noqa: BLE001
        print("mujoco not importable, skipped runtime validation:", exc)
        return 0

    model = mujoco.MjModel.from_xml_path(args.out)
    data = mujoco.MjData(model)
    print(f"compile OK: nbody={model.nbody} ngeom={model.ngeom} nmesh={model.nmesh} "
          f"nq={model.nq} nu={model.nu}")
    mujoco.mj_forward(model, data)
    start_z = data.qpos[2]
    for _ in range(500):                      # 1 s at 2 ms
        mujoco.mj_step(model, data)
    finite = bool(np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all())
    print(f"1 s settle: finite={finite} rover z={data.qpos[2]:.3f} (start {start_z:.3f}) "
          f"|sun|={np.linalg.norm(model.light_dir[0]):.3f}")

    # 2D check: how many rocks does the 1.125 m roof plane actually cut?
    roof_hits = 0
    for i in range(model.ngeom):
        gid = model.geom(i).id
        if model.geom_type[gid] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        pnt = data.geom_xpos[gid]
        # sample the mesh AABB in world frame via its vertices
        mid = model.mesh_vertadr[model.geom_dataid[gid]]
        cnt = model.mesh_vertnum[model.geom_dataid[gid]]
        verts = model.mesh_vert[mid:mid + cnt]
        mat = data.geom_xmat[gid].reshape(3, 3)
        world_z = (verts @ mat.T + pnt)[:, 2]
        if world_z.min() <= 1.125 <= world_z.max():
            roof_hits += 1
    print(f"rocks intersecting the 1.125 m roof scan plane: {roof_hits}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
