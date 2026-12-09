"""Convert the downloaded Poly Haven glTF rock meshes to Wavefront OBJ (+MTL).

Design notes
------------
* glTF is Y-up; MuJoCo/MJCF work in Z-up.  The exported OBJ is therefore rotated
  by -90 deg about X  ->  (x, y, z)_obj = (x, z, -y)_gltf, so the rocks stand on
  the ground plane when imported with ``<mesh ...>`` without extra rotation.
* Vertex scale is kept 1:1 (metres).  Rocks are small on purpose (0.05-0.25 m);
  the scene layout doc gives the scale factors used for 0.5-2 m boulders.
* Also writes ``environments/assets/meshes/_mesh_stats.json`` with vertex /
  triangle counts and bounding boxes, used by the asset catalog and README.

Usage:
    python tools/gltf_to_obj.py
"""
from __future__ import annotations

import json
import os
import struct

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GLTF_DIR = os.path.join(ROOT, "environments", "assets", "meshes", "original", "gltf")
OBJ_DIR = os.path.join(ROOT, "environments", "assets", "meshes")
KEYS = [f"rock_{i:02d}" for i in range(1, 8)]

COMPONENT = {5120: ("b", 1), 5121: ("B", 1), 5122: ("h", 2), 5123: ("H", 2),
             5125: ("I", 4), 5126: ("f", 4)}
NCOMP = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}
DTYPE = {"SCALAR": "f4", "VEC2": "f4", "VEC3": "f4", "VEC4": "f4"}


def read_accessor(doc: dict, buffers: dict, idx: int) -> np.ndarray:
    acc = doc["accessors"][idx]
    n = acc["count"]
    ncomp = NCOMP[acc["type"]]
    fmt, size = COMPONENT[acc["componentType"]]
    bv = doc["bufferViews"][acc["bufferView"]]
    data = buffers[bv["buffer"]]
    start = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
    stride = bv.get("byteStride") or ncomp * size
    if stride == ncomp * size:
        arr = np.frombuffer(data, dtype=np.dtype("<" + fmt), count=n * ncomp,
                            offset=start).reshape(n, ncomp)
    else:  # interleaved
        raw = np.frombuffer(data, dtype=np.uint8, count=stride * n, offset=start)
        view = raw.reshape(n, stride)[:, : ncomp * size].copy()
        arr = view.view(np.dtype("<" + fmt)).reshape(n, ncomp)
    if acc.get("normalized") and fmt in "BbHh":
        arr = arr.astype(np.float64) / {"b": 127.0, "B": 255.0, "h": 32767.0, "H": 65535.0}[fmt]
    out = arr.astype(np.float64)
    return out[:, 0] if ncomp == 1 else out


def node_matrix(node: dict) -> np.ndarray:
    if "matrix" in node:
        return np.array(node["matrix"], dtype=np.float64).reshape(4, 4).T
    m = np.eye(4)
    t = node.get("translation", [0, 0, 0])
    r = node.get("rotation", [0, 0, 0, 1])  # xyzw
    s = node.get("scale", [1, 1, 1])
    x, y, z, w = r
    rot = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])
    m[:3, :3] = rot @ np.diag(s)
    m[:3, 3] = t
    return m


def collect(doc: dict, buffers: dict):
    """Return list of (material_index, positions, normals, uvs, faces) in world space."""
    out = []
    scene = doc["scenes"][doc.get("scene", 0)]
    stack = [(ni, np.eye(4)) for ni in scene["nodes"]]
    while stack:
        ni, parent = stack.pop()
        node = doc["nodes"][ni]
        world = parent @ node_matrix(node)
        if "mesh" in node:
            for prim in doc["meshes"][node["mesh"]]["primitives"]:
                attrs = prim["attributes"]
                pos = read_accessor(doc, buffers, attrs["POSITION"])
                pos = (world[:3, :3] @ pos.T).T + world[:3, 3]
                nrm = None
                if "NORMAL" in attrs:
                    nrm = read_accessor(doc, buffers, attrs["NORMAL"])
                    nrm = (world[:3, :3] @ nrm.T).T
                    nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
                uv = read_accessor(doc, buffers, attrs["TEXCOORD_0"]) if "TEXCOORD_0" in attrs else None
                faces = read_accessor(doc, buffers, prim["indices"]).astype(np.int64)
                out.append((prim.get("material", 0), pos, nrm, uv, faces.reshape(-1, 3)))
        for ch in node.get("children", []):
            stack.append((ch, world))
    return out


def to_zup(v: np.ndarray) -> np.ndarray:
    """glTF Y-up -> MuJoCo Z-up."""
    out = np.empty_like(v)
    out[:, 0] = v[:, 0]
    out[:, 1] = v[:, 2]
    out[:, 2] = -v[:, 1]
    return out


def main() -> int:
    stats = {}
    for key in KEYS:
        if not os.path.isdir(os.path.join(GLTF_DIR, key)):
            continue
        gltf_path = os.path.join(GLTF_DIR, key, f"{key}.gltf")
        with open(gltf_path, encoding="utf-8") as fh:
            doc = json.load(fh)
        buffers = {}
        for bi, b in enumerate(doc["buffers"]):
            uri = b["uri"]
            assert not uri.startswith("data:"), "embedded buffers not handled"
            with open(os.path.join(os.path.dirname(gltf_path), uri), "rb") as fh:
                buffers[bi] = fh.read()

        prims = collect(doc, buffers)
        diff_tex = os.path.join(GLTF_DIR, key, "textures", f"{key.replace('rock_', 'moon_rock_')}_diff_1k.jpg")

        obj_path = os.path.join(OBJ_DIR, f"{key}.obj")
        mtl_path = os.path.join(OBJ_DIR, f"{key}.mtl")
        tex_out = os.path.join(OBJ_DIR, "textures", f"{key}_diff.jpg")
        os.makedirs(os.path.dirname(tex_out), exist_ok=True)
        if os.path.exists(diff_tex):
            with open(diff_tex, "rb") as src, open(tex_out, "wb") as dst:
                dst.write(src.read())

        nv = nf = 0
        lines = [f"# {key} - Poly Haven CC0 lunar rock, glTF -> OBJ, Z-up (MuJoCo)",
                 f"# source: https://polyhaven.com/a/{key.replace('rock_', 'moon_rock_')}", ""]
        for mi, pos, nrm, uv, faces in prims:
            pos = to_zup(pos)
            if nrm is not None:
                nrm = to_zup(nrm)
            base = nv
            lines.append(f"g {key}_part{mi}")
            for p in pos:
                lines.append(f"v {p[0]:.6f} {p[1]:.6f} {p[2]:.6f}")
            if uv is not None:
                for t in uv:
                    lines.append(f"vt {t[0]:.6f} {t[1]:.6f}")
            if nrm is not None:
                for n in nrm:
                    lines.append(f"vn {n[0]:.6f} {n[1]:.6f} {n[2]:.6f}")
            lines.append(f"usemtl {key}_mat")
            for tri in faces:
                a, b, c = (int(tri[0] + 1 + base), int(tri[1] + 1 + base), int(tri[2] + 1 + base))
                if uv is not None and nrm is not None:
                    lines.append(f"f {a}/{a}/{a} {b}/{b}/{b} {c}/{c}/{c}")
                elif nrm is not None:
                    lines.append(f"f {a}//{a} {b}//{b} {c}//{c}")
                else:
                    lines.append(f"f {a} {b} {c}")
            nv += len(pos)
            nf += len(faces)

        with open(obj_path, "w", encoding="utf-8") as fh:
            fh.write("\n".join(lines) + "\n")
        with open(mtl_path, "w", encoding="utf-8") as fh:
            rel = os.path.relpath(tex_out, OBJ_DIR).replace("\\", "/")
            fh.write(
                f"# {key} material (Poly Haven CC0)\n"
                f"newmtl {key}_mat\nKa 1 1 1\nKd 1 1 1\nKs 0.02 0.02 0.02\nNs 8\nillum 2\n"
                f"map_Kd {rel}\n")

        allpos = np.vstack([p for _, p, _, _, _ in prims])
        allpos = to_zup(allpos)
        mins, maxs = allpos.min(axis=0), allpos.max(axis=0)
        stats[key] = {
            "vertices": int(nv),
            "triangles": int(nf),
            "bbox_min_m": [round(float(v), 4) for v in mins],
            "bbox_max_m": [round(float(v), 4) for v in maxs],
            "size_m": [round(float(v), 4) for v in (maxs - mins)],
            "obj": os.path.relpath(obj_path, ROOT).replace("\\", "/"),
            "obj_bytes": os.path.getsize(obj_path),
        }
        print(f"{key}: {nv} verts, {nf} tris, size={stats[key]['size_m']} m, "
              f"{os.path.getsize(obj_path)/1e6:.2f} MB", flush=True)

    out = os.path.join(OBJ_DIR, "_mesh_stats.json")
    with open(out, "w", encoding="utf-8") as fh:
        json.dump(stats, fh, indent=2)
    print("wrote", out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
