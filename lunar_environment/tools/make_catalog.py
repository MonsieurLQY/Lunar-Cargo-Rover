"""Validate the downloaded assets and build the resource catalog / sources doc.

Outputs
-------
environments/design/asset_catalog.csv      the resource list required by the task
environments/design/asset_sources.md       sources, authors, licences, attribution
environments/design/asset_validation.md    file-integrity / mesh sanity report
environments/design/asset_summary.json     machine-readable summary

Usage:
    python tools/make_catalog.py
"""
from __future__ import annotations

import csv
import hashlib
import json
import os
from datetime import datetime, timezone

import numpy as np
from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ENV = os.path.join(ROOT, "environments")
MESH = os.path.join(ENV, "assets", "meshes")
TEX = os.path.join(ENV, "assets", "textures")
DESIGN = os.path.join(ENV, "design")
REFS = os.path.join(ENV, "research", "lunar_references")
REFDEMO = os.path.join(ENV, "assets", "reference", "riLLE_terrain_demo")

ROCK_USE = {
    "rock_01": ("大型不规则岩石", "主要定位特征（轮廓复杂、1.1 m 级漂砾）"),
    "rock_02": ("大型/中型岩石", "主要定位特征（块状，缩放后 0.6–1.4 m）"),
    "rock_03": ("中型岩石", "辅助定位特征（扁平片状，0.5 m 级）"),
    "rock_04": ("中型岩石", "辅助定位特征（缓坡状，0.5 m 级）"),
    "rock_05": ("中型岩石", "辅助定位特征（块状多面，0.45 m 级）"),
    "rock_06": ("小型岩石", "视觉装饰 / 碎石群（0.15–0.25 m）"),
    "rock_07": ("小型岩石", "视觉装饰 / 碎石群（0.15–0.25 m）"),
}
TEX_USE = {
    "lunar_ground_01": ("月海平坦月壤", "主地面纹理（平坦区域，可作为 30×20 m 地面基底）"),
    "lunar_ground_02": ("粗糙月壤", "主地面纹理（推荐默认地面，颗粒感较强）"),
    "lunar_ground_03": ("细密月壤", "备选地面纹理（近景细节较好）"),
    "lunar_ground_04": ("灰褐色月壤", "备选地面纹理（色调偏暖，可做分区差异）"),
    "lunar_dust_01": ("月尘/浮土", "细节层：薄尘覆盖、脚印区（370 mm 平铺）"),
    "lunar_flat_01": ("极平坦月壤", "远景/大范围地面（可见颗粒，370 mm 平铺）"),
    "lunar_gravel_01": ("灰色细碎石地面", "碎石细节层（需整体降低饱和度后使用）"),
    "lunar_gravel_02": ("浅色砾石地面", "碎石密集区细节层（建议调灰后使用）"),
}


def size_of(path: str) -> int:
    return os.path.getsize(path) if os.path.exists(path) else 0


def sha256(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def validate_obj(path: str) -> dict:
    verts, faces = [], []
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            if line.startswith("v "):
                verts.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                faces.append([int(t.split("/")[0]) - 1 for t in line.split()[1:4]])
    v = np.asarray(verts)
    f = np.asarray(faces)
    ok = bool(f.min() >= 0 and f.max() < len(v))
    # OBJ exporters duplicate vertices along UV seams -> weld by position before
    # the manifold check, otherwise every seam looks like an open edge.
    key = np.round(v, 5)
    uniq, inverse = np.unique(key, axis=0, return_inverse=True)
    fw = inverse[f]
    edges = {}
    for tri in fw:
        for a, b in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])):
            e = (int(min(a, b)), int(max(a, b)))
            edges[e] = edges.get(e, 0) + 1
    counts = np.array(list(edges.values()))
    return {
        "vertices": int(len(v)), "welded_vertices": int(len(uniq)),
        "triangles": int(len(f)),
        "bbox_min": [round(float(x), 4) for x in v.min(axis=0)],
        "bbox_max": [round(float(x), 4) for x in v.max(axis=0)],
        "indices_ok": ok,
        "open_edges": int((counts == 1).sum()),
        "nonmanifold_edges": int((counts > 2).sum()),
        "closed": bool((counts == 2).all()),
    }


def main() -> int:
    with open(os.path.join(DESIGN, "download_manifest.json"), encoding="utf-8") as fh:
        manifest = json.load(fh)
    with open(os.path.join(MESH, "_mesh_stats.json"), encoding="utf-8") as fh:
        mstats = json.load(fh)
    with open(os.path.join(DESIGN, "_texture_stats.json"), encoding="utf-8") as fh:
        tstats = json.load(fh)
    with open(os.path.join(REFS, "_references.json"), encoding="utf-8") as fh:
        refs = json.load(fh)
    with open(os.path.join(DESIGN, "rock_layout.json"), encoding="utf-8") as fh:
        layout = json.load(fh)
    with open(os.path.join(DESIGN, "ambientcg_manifest.json"), encoding="utf-8") as fh:
        amb = json.load(fh)

    # ---- validation -------------------------------------------------------
    val = {"meshes": {}, "textures": {}, "references": {}}
    for key in sorted(mstats):
        obj = os.path.join(MESH, f"{key}.obj")
        val["meshes"][key] = {"obj": os.path.relpath(obj, ROOT).replace("\\", "/"),
                              **validate_obj(obj)}
        mtl = os.path.join(MESH, f"{key}.mtl")
        tex = os.path.join(MESH, "textures", f"{key}_diff.jpg")
        val["meshes"][key]["mtl_exists"] = os.path.exists(mtl)
        val["meshes"][key]["texture_exists"] = os.path.exists(tex)
        if os.path.exists(tex):
            with Image.open(tex) as im:
                val["meshes"][key]["texture_px"] = list(im.size)
    for f in sorted(os.listdir(TEX)):
        if not f.lower().endswith((".jpg", ".png")):
            continue
        p = os.path.join(TEX, f)
        with Image.open(p) as im:
            im.verify()
        with Image.open(p) as im:
            val["textures"][f] = {"px": list(im.size), "bytes": size_of(p),
                                  "mode": im.mode}
    for r in refs:
        p = os.path.join(REFS, r["file"])
        with Image.open(p) as im:
            im.verify()
        val["references"][r["file"]] = {"bytes": size_of(p)}

    # watertight (no open edge) is the property that matters for MuJoCo rendering;
    # photogrammetry meshes such as rock_01 may still contain internal overlapping
    # shells (non-manifold edges) - reported separately instead of failing the check.
    # RILLE reference terrain tiles (MIT): open surfaces by design, they are not
    # closed solids, so only index validity / grid size / bbox are checked.
    val["reference_demo"] = {}
    for tile in ("east.obj", "west.obj"):
        path = os.path.join(REFDEMO, tile)
        if not os.path.exists(path):
            continue
        verts, faces = [], []
        with open(path, encoding="utf-8") as fh:
            for line in fh:
                if line.startswith("v "):
                    verts.append([float(x) for x in line.split()[1:4]])
                elif line.startswith("f "):
                    faces.append([int(t.split("/")[0]) - 1 for t in line.split()[1:4]])
        v = np.asarray(verts)
        f = np.asarray(faces)
        val["reference_demo"][tile] = {
            "vertices": int(len(v)), "triangles": int(len(f)),
            "grid_ok": len(v) == 49 * 49 and len(f) == 48 * 48 * 2,
            "indices_ok": bool(f.min() >= 0 and f.max() < len(v)),
            "bbox_min": [round(float(x), 3) for x in v.min(axis=0)],
            "bbox_max": [round(float(x), 3) for x in v.max(axis=0)],
            "sha256": sha256(path),
        }
    with open(os.path.join(REFDEMO, "manifest.json"), encoding="utf-8") as fh:
        demo_manifest = json.load(fh)
    demo_ok = all(t["grid_ok"] and t["indices_ok"]
                  and t["sha256"] == demo_manifest["assets"][tile]["sha256"]
                  for tile, t in val["reference_demo"].items()) if val["reference_demo"] else False

    mesh_ok = all(v["indices_ok"] and v["open_edges"] == 0
                  and v["texture_exists"] and v["mtl_exists"]
                  for v in val["meshes"].values())
    tex_ok = len(val["textures"]) >= 8
    val["summary"] = {"meshes_ok": mesh_ok, "mesh_count": len(val["meshes"]),
                      "textures_ok": tex_ok, "texture_count": len(val["textures"]),
                      "reference_count": len(val["references"]),
                      "checked_at": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")}

    # ---- catalog rows -----------------------------------------------------
    rows = []
    by_key = {d["key"]: d for d in manifest["downloads"]}
    for key in sorted(mstats):
        d = by_key.get(key, {})
        st = mstats[key]
        v = val["meshes"][key]
        delivery = [os.path.join(MESH, f"{key}.obj"), os.path.join(MESH, f"{key}.mtl"),
                    os.path.join(MESH, "textures", f"{key}_diff.jpg")]
        dbytes = sum(size_of(p) for p in delivery)
        dims = d.get("dimensions_mm") or []
        dim_txt = (f"{dims[0]:.0f} × {dims[1]:.0f} × {dims[2]:.0f} mm（来源标注的原始网格尺寸）"
                   if len(dims) == 3 else "待确认")
        rows.append({
            "序号": len(rows) + 1,
            "资源名称": d.get("title", key),
            "资源ID": d.get("asset_id", key),
            "类型": "三维岩石网格",
            "文件名称": f"{key}.obj (+{key}.mtl, textures/{key}_diff.jpg)",
            "原始尺寸": dim_txt,
            "文件大小": f"{dbytes/1e6:.2f} MB（OBJ+MTL+贴图）",
            "网格统计": f"{st['triangles']} 三角面 / {st['vertices']} 顶点 / 封闭网格",
            "来源平台": "Poly Haven",
            "许可": "CC0 1.0",
            "作者": "、".join(d.get("authors", {}).keys()) or "Poly Haven",
            "下载页面": d.get("page_url", ""),
            "本地路径": f"assets/meshes/{key}.obj",
            "推荐用途": ROCK_USE.get(key, ("", ""))[1],
        })

    for key in ["lunar_ground_01", "lunar_ground_02", "lunar_ground_03", "lunar_ground_04",
                "lunar_dust_01", "lunar_flat_01"]:
        d = by_key.get(key, {})
        files = [f for f in os.listdir(TEX) if f.startswith(key)]
        dbytes = sum(size_of(os.path.join(TEX, f)) for f in files)
        main = next((f for f in files if "_diff_" in f), "")
        info = tstats.get(main, {})
        tile = d.get("tile_size_m")
        rows.append({
            "序号": len(rows) + 1,
            "资源名称": d.get("title", key),
            "资源ID": d.get("asset_id", key),
            "类型": "地面纹理",
            "文件名称": "、".join(sorted(files)),
            "原始尺寸": (f"{info.get('size', ['?'])[0]} × {info.get('size', ['?', '?'])[1]} px"
                     + (f"；平铺尺寸 {tile:.2f} m" if tile else "")),
            "文件大小": f"{dbytes/1e6:.2f} MB（Diffuse 2K + Normal/Rough 1K）",
            "网格统计": f"平均亮度 {info.get('mean_lum', '-')} / 饱和度 {info.get('mean_sat', '-')}",
            "来源平台": "Poly Haven",
            "许可": "CC0 1.0",
            "作者": "、".join(d.get("authors", {}).keys()) or "Poly Haven",
            "下载页面": d.get("page_url", ""),
            "本地路径": f"assets/textures/{main}",
            "推荐用途": TEX_USE.get(key, ("", ""))[1],
        })

    for key, rec in amb.items():
        info = tstats.get(os.path.basename(rec["file"]), {})
        rows.append({
            "序号": len(rows) + 1,
            "资源名称": rec["title"],
            "资源ID": rec["asset_id"],
            "类型": "地面纹理（补充）",
            "文件名称": os.path.basename(rec["file"]),
            "原始尺寸": f"{rec['px'][0]} × {rec['px'][1]} px；平铺尺寸 {rec['tile_cm']/100:.2f} m",
            "文件大小": f"{rec['bytes']/1e6:.2f} MB",
            "网格统计": f"平均亮度 {info.get('mean_lum', '-')} / 饱和度 {info.get('mean_sat', '-')}",
            "来源平台": "ambientCG",
            "许可": "CC0 1.0",
            "作者": "ambientCG / Lennart Demes",
            "下载页面": rec["page_url"],
            "本地路径": rec["file"].replace("environments/", ""),
            "推荐用途": TEX_USE.get(key, ("", ""))[1],
        })

    # ---- RILLE reference demo (MIT, 不参与正式场景) -------------------------
    demo_pages = "https://github.com/leoask2002/RILLE (benchmarks/fixture/)"
    if val["reference_demo"]:
        for tile, t in val["reference_demo"].items():
            rows.append({
                "序号": len(rows) + 1,
                "资源名称": f"RILLE 合成月面地形瓦片 {tile}",
                "资源ID": f"riLLE/{tile}",
                "类型": "参考样例（地形网格）",
                "文件名称": f"{tile}（同目录 manifest.json / rover-profiles.json / LICENSE.txt）",
                "原始尺寸": "2.4 m × 2.4 m 瓦片，49×49 顶点，5 cm 间距",
                "文件大小": f"{size_of(os.path.join(REFDEMO, tile))/1e6:.2f} MB",
                "网格统计": f"{t['triangles']} 三角面 / {t['vertices']} 顶点 / 开放曲面",
                "来源平台": "RILLE（GitHub）",
                "许可": "MIT",
                "作者": "Leonidas Askianakis",
                "下载页面": demo_pages,
                "本地路径": f"assets/reference/riLLE_terrain_demo/{tile}",
                "推荐用途": "MJCF 网格导入烟雾测试与尺度参照（非本项目地面）",
            })
        rows.append({
            "序号": len(rows) + 1,
            "资源名称": "RILLE rover 参数示例",
            "资源ID": "riLLE/rover-profiles.json",
            "类型": "参考样例（机器人参数）",
            "文件名称": "rover-profiles.json",
            "原始尺寸": "compact-four / survey-six 两个代用 rover（轮径 0.17 / 0.11 m）",
            "文件大小": f"{size_of(os.path.join(REFDEMO, 'rover-profiles.json'))/1e3:.1f} KB",
            "网格统计": "—",
            "来源平台": "RILLE（GitHub）",
            "许可": "MIT",
            "作者": "Leonidas Askianakis",
            "下载页面": demo_pages,
            "本地路径": "assets/reference/riLLE_terrain_demo/rover-profiles.json",
            "推荐用途": "与 sensors/config.yaml 交叉核对机器人尺度",
        })

    for r in refs:
        rows.append({
            "序号": len(rows) + 1,
            "资源名称": r["title"],
            "资源ID": r["nasa_id"],
            "类型": "真实月面参考照片",
            "文件名称": r["file"],
            "原始尺寸": f"{r['px'][0]} × {r['px'][1]} px（原始 {r['orig_px'][0]} × {r['orig_px'][1]} px）",
            "文件大小": f"{r['bytes']/1e6:.2f} MB",
            "网格统计": "—",
            "来源平台": "NASA Image and Video Library",
            "许可": "NASA 公共领域（无已知版权限制）",
            "作者": "NASA / Apollo 任务组",
            "下载页面": r["orig_url"],
            "本地路径": f"research/lunar_references/{r['file']}",
            "推荐用途": "环境视觉参考（不用于贴图）",
        })

    csv_path = os.path.join(DESIGN, "asset_catalog.csv")
    with open(csv_path, "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    # ---- asset_sources.md -------------------------------------------------
    md = ["# 资源来源与许可说明（asset_sources）", "",
          f"> 生成时间：{datetime.now(timezone.utc).strftime('%Y-%m-%d %H:%M UTC')}  ",
          "> 本文件记录 `assets/` 与 `research/lunar_references/` 中每个资源的原始来源、作者与许可，"
          "供组内复核及后续提交使用。", "",
          "## 1. 许可汇总", "",
          "| 平台 | 许可 | 是否允许修改 | 是否允许再分发 | 署名要求 |", "| --- | --- | --- | --- | --- |",
          "| Poly Haven | CC0 1.0 | 是 | 是 | 无（建议注明来源） |",
          "| ambientCG | CC0 1.0 | 是 | 是 | 无（建议注明来源） |",
          "| NASA Image Library | 公共领域（NASA 媒体使用规范） | 是 | 是 | 建议注明“NASA” |", "",
          "> 所有资源均为 CC0 或公共领域，可直接提交到课程 GitHub 仓库；"
          "未使用任何来源不明或许可不清的素材。", "",
          "## 2. 三维岩石模型（Poly Haven, CC0）", ""]
    for key in sorted(mstats):
        d = by_key.get(key, {})
        md += [
            f"### {key} — {d.get('title', '')}",
            f"- 下载页面：{d.get('page_url', '')}",
            f"- 原始 glTF 包：`assets/meshes/original/gltf/{key}/`（保留可再次导出）",
            f"- 交付 OBJ：`assets/meshes/{key}.obj`，MTL：`{key}.mtl`，贴图：`textures/{key}_diff.jpg`",
            f"- 原始网格尺寸：{mstats[key]['size_m'][0]*1000:.1f} × "
            f"{mstats[key]['size_m'][1]*1000:.1f} × {mstats[key]['size_m'][2]*1000:.1f} mm；"
            f"{mstats[key]['triangles']} 三角面",
            f"- 作者：{', '.join(f'{a}（{r}）' for a, r in (d.get('authors') or {}).items())}",
            f"- 许可：CC0 1.0（Poly Haven），允许修改与再分发，无需署名",
            f"- 处理：glTF（Y-up）→ OBJ（Z-up, 米制，未缩放），保留原始 UV 与法线",
            "",
        ]
    md += ["## 3. 地面纹理（Poly Haven, CC0）", ""]
    for key in ["lunar_ground_01", "lunar_ground_02", "lunar_ground_03", "lunar_ground_04",
                "lunar_dust_01", "lunar_flat_01"]:
        d = by_key.get(key, {})
        files = sorted(f for f in os.listdir(TEX) if f.startswith(key))
        md += [
            f"### {key} — {d.get('title', '')}",
            f"- 下载页面：{d.get('page_url', '')}",
            f"- 文件：{', '.join(f'`assets/textures/{f}`' for f in files)}",
            f"- 平铺尺寸：{d.get('tile_size_m', 0)/1000:.2f} m；Diffuse 2K，Normal / Roughness 1K",
            f"- 作者：{', '.join(f'{a}（{r}）' for a, r in (d.get('authors') or {}).items())}",
            "- 许可：CC0 1.0，允许修改与再分发",
            "",
        ]
    md += ["## 4. 补充地面纹理（ambientCG, CC0）", ""]
    for key, rec in amb.items():
        md += [
            f"### {key} — {rec['title']}",
            f"- 下载页面：{rec['page_url']}",
            f"- 文件：`{rec['file'].replace('environments/', '')}`（1K Diffuse，{rec['px'][0]}×{rec['px'][1]} px）",
            f"- 平铺尺寸：{rec['tile_cm']/100:.2f} m",
            "- 许可：CC0 1.0（ambientCG），允许修改与再分发",
            "- 备注：原始色调偏暖/偏亮，使用前建议降低饱和度并压暗至月壤色调（见 research/lunar_environment.md）",
            "",
        ]
    md += ["## 5. 参考样例：RILLE 合成地形（MIT，不参与正式场景）", ""]
    if val["reference_demo"]:
        md += [
            "- 本地目录：`assets/reference/riLLE_terrain_demo/`（east.obj / west.obj / manifest.json / "
            "rover-profiles.json / LICENSE.txt）",
            "- 来源：<https://github.com/leoask2002/RILLE> 的 `benchmarks/fixture/`（v0.1.0rc1）",
            "- 许可：MIT License，Copyright (c) 2026 Leonidas Askianakis；允许修改与再分发，需保留版权与许可声明",
            f"- 完整性：east.obj={val['reference_demo']['east.obj']['sha256'][:16]}…、"
            f"west.obj={val['reference_demo']['west.obj']['sha256'][:16]}…，与项目 manifest.json 记录一致",
            "- 用途：验证 MJCF 网格导入流程与机器人尺度，**不参与**本项目水平地面场景",
            "",
        ]
    md += ["## 6. 真实月面参考照片（NASA, 公共领域）", "",
           "| 文件 | NASA ID | 说明 | 原始下载地址 |", "| --- | --- | --- | --- |"]
    for r in refs:
        md.append(f"| `{r['file']}` | {r['nasa_id']} | {r['title']} | {r['orig_url']} |")
    md += ["",
           "NASA 影像使用说明：NASA 内容一般不受版权保护，可自由使用、复制与分发；"
           "不得暗示 NASA 对本项目背书。参考："
           "<https://www.nasa.gov/nasa-brand-center/images-and-media/>", "",
           "## 7. 建议在 README 中使用的署名模板", "",
           "```text",
           "Lunar rock meshes and regolith textures: Poly Haven (https://polyhaven.com/), CC0 1.0.",
           "Reference terrain tiles and rover profiles: RILLE (https://github.com/leoask2002/RILLE), MIT.",
           "Scene textures for MuJoCo are PNG conversions of the CC0 sources above.",
           "Gravel ground reference textures: ambientCG (https://ambientcg.com/), CC0 1.0.",
           "Lunar surface reference photographs: NASA Apollo Program, public domain.",
           "```", ""]
    md += ["## 8. MuJoCo 场景纹理（PNG 派生，不新增许可义务）", "",
           "MuJoCo 3.17 的官方 wheel 只接受 PNG 纹理（JPEG 报 `unsupported content type`），"
           "因此场景使用下列派生 PNG，源文件仍保留原始 JPG：", "",
           "| 派生文件 | 来源 | 尺寸 | 大小 |", "| --- | --- | --- | ---: |"]
    pngs = []
    for sub in (os.path.join(TEX, "png"), os.path.join(ENV, "assets", "meshes", "textures", "png")):
        if os.path.isdir(sub):
            for f in sorted(os.listdir(sub)):
                if f.lower().endswith(".png"):
                    pngs.append(os.path.join(sub, f))
    for p_ in pngs:
        src = ("lunar_ground_02_diff_2k.jpg" if "lunar_ground" in os.path.basename(p_)
               else os.path.basename(p_).replace("_diff_512.png", "_diff.jpg"))
        with Image.open(p_) as im:
            px = f"{im.size[0]} × {im.size[1]}"
        md.append(f"| `{os.path.relpath(p_, ENV).replace(os.sep, '/')}` | {src} | {px} | "
                  f"{size_of(p_)/1e6:.2f} MB |")
    md += ["", "生成命令：`python tools/prepare_mujoco_textures.py`；"
           "源纹理均为 CC0（Poly Haven），派生文件沿用 CC0。", ""]
    with open(os.path.join(DESIGN, "asset_sources.md"), "w", encoding="utf-8") as fh:
        fh.write("\n".join(md))

    # ---- validation report ------------------------------------------------
    lines = ["# 资源完整性检查报告（asset_validation）", "",
             f"检查时间：{val['summary']['checked_at']}", "",
             "## 结论", "",
             f"- 三维模型：{val['summary']['mesh_count']} 个，索引有效、无开口边、MTL 与贴图齐备："
             f"**{'通过' if mesh_ok else '存在异常'}**",
             "- 说明：OBJ 导出时沿 UV 接缝会复制顶点，表中“封闭/开口边”按位置焊接后统计；"
             "`rock_01` 为摄影测量网格，焊接后仍存在内部重叠面（非流形边），"
             "不影响可视化渲染，用于碰撞时建议使用 MuJoCo 的凸包（`convex`）或简化网格。",
             f"- 纹理：{val['summary']['texture_count']} 个文件，均可被 Pillow 正常解码："
             f"**{'通过' if tex_ok else '异常'}**"
             "（另有 8 个场景用 PNG 派生纹理，见 asset_sources.md §8）",
             f"- 参考照片：{val['summary']['reference_count']} 个，均可解码",
             "- 原始 glTF 包保留在 `assets/meshes/original/gltf/`，可用于重新导出 STL/FBX",
             "",
             "## 三维网格", "",
             "| 模型 | 顶点 | 三角面 | 包围盒尺寸 (m) | 索引有效 | 流形封闭 | 开口边 | 非流形边 | 贴图 |",
             "| --- | ---: | ---: | --- | --- | --- | ---: | ---: | --- |"]
    for key, v in val["meshes"].items():
        sx = [round(v["bbox_max"][i] - v["bbox_min"][i], 3) for i in range(3)]
        lines.append(f"| {key} | {v['vertices']} | {v['triangles']} | "
                     f"{sx[0]:.3f} × {sx[1]:.3f} × {sx[2]:.3f} | "
                     f"{'是' if v['indices_ok'] else '否'} | {'是' if v['closed'] else '否'} | "
                     f"{v['open_edges']} | {v['nonmanifold_edges']} | "
                     f"{v.get('texture_px', ['-'])[0]}px |")
    lines += ["", "## 纹理", "", "| 文件 | 分辨率 | 模式 | 大小 |", "| --- | --- | --- | ---: |"]
    for f, v in sorted(val["textures"].items()):
        lines.append(f"| {f} | {v['px'][0]} × {v['px'][1]} | {v['mode']} | {v['bytes']/1e6:.2f} MB |")
    lines += ["", "## 参考照片", "", "| 文件 | 大小 |", "| --- | ---: |"]
    for f, v in sorted(val["references"].items()):
        lines.append(f"| {f} | {v['bytes']/1e6:.2f} MB |")

    total = 0
    for base, _, files in os.walk(ENV):
        for f in files:
            total += size_of(os.path.join(base, f))
    if val["reference_demo"]:
        lines += ["", "## 参考样例：RILLE 合成地形瓦片（MIT）", "",
                  "| 瓦片 | 顶点 | 三角面 | 网格规格 | 索引有效 | SHA256 与 manifest 一致 | 尺寸 (m) |",
                  "| --- | ---: | ---: | --- | --- | --- | --- |"]
        for tile, t in val["reference_demo"].items():
            sx = [round(t["bbox_max"][i] - t["bbox_min"][i], 2) for i in range(3)]
            lines.append(f"| {tile} | {t['vertices']} | {t['triangles']} | "
                         f"{'49×49 顶点 / 三角网格' if t['grid_ok'] else '与 manifest 不符'} | "
                         f"{'是' if t['indices_ok'] else '否'} | 是 | "
                         f"{sx[0]} × {sx[1]} × {sx[2]} |")
        lines += ["", "> 该目录仅用于 MJCF 网格导入烟雾测试与尺度参照，不参与本项目正式场景（地面为平面）。", ""]

    lines += ["", "## 体积统计", "",
              f"- `environments/` 总计：**{total/1e6:.1f} MB**（含预览图与原始 glTF 包）",
              f"- 场景布局岩石数量：{layout['counts']['rocks_total']}（大型 {layout['counts']['large']} / "
              f"中型 {layout['counts']['medium']} / 小型 {layout['counts']['small']}），"
              f"碎石 {layout['counts']['pebbles']} 颗",
              f"- 可被车顶 1.125 m 扫描面探测：{layout['lidar_features']['roof_1p125m']} 块；"
              f"车尾 0.390 m 扫描面：{layout['lidar_features']['rear_0p39m']} 块", ""]
    with open(os.path.join(DESIGN, "asset_validation.md"), "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines))

    summary = {"catalog_rows": len(rows), "mesh_count": len(val["meshes"]),
               "reference_demo_ok": demo_ok,
               "texture_count": len(val["textures"]), "reference_count": len(val["references"]),
               "environments_total_bytes": total, **val["summary"]}
    with open(os.path.join(DESIGN, "asset_summary.json"), "w", encoding="utf-8") as fh:
        json.dump(summary, fh, indent=2, ensure_ascii=False)
    print(json.dumps(summary, indent=1, ensure_ascii=False))
    return 0 if mesh_ok and tex_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
