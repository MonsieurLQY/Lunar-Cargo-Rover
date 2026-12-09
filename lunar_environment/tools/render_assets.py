"""Render preview sheets for the collected assets.

* rock meshes  -> environments/assets/meshes/previews/rock_XX_preview.png
                 environments/design/mesh_preview_sheet.png  (contact sheet)
* ground textures -> environments/design/texture_preview_sheet.png (2x2 tiled
                 crops + colour statistics: mean RGB / luminance / saturation)

Rendering is a small orthographic painter's-algorithm rasteriser (no extra
dependencies besides Pillow + numpy).

Usage:
    python tools/render_assets.py
"""
from __future__ import annotations

import json
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ENV = os.path.join(ROOT, "environments")
MESH_DIR = os.path.join(ENV, "assets", "meshes")
TEX_DIR = os.path.join(ENV, "assets", "textures")
DESIGN = os.path.join(ENV, "design")
PREVIEWS = os.path.join(MESH_DIR, "previews")

BG_TOP = np.array([26, 27, 30], dtype=np.float64)
BG_BOT = np.array([54, 55, 58], dtype=np.float64)
ROCK_BASE = np.array([176, 172, 163], dtype=np.float64)


def load_obj(path: str):
    verts, faces = [], []
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            if line.startswith("v "):
                verts.append([float(x) for x in line.split()[1:4]])
            elif line.startswith("f "):
                idx = [int(tok.split("/")[0]) - 1 for tok in line.split()[1:4]]
                faces.append(idx)
    return np.asarray(verts, dtype=np.float64), np.asarray(faces, dtype=np.int64)


def render(verts: np.ndarray, faces: np.ndarray, az_deg: float, el_deg: float,
           size: int = 420, ss: int = 2) -> Image.Image:
    az, el = np.radians(az_deg), np.radians(el_deg)
    center = (verts.max(axis=0) + verts.min(axis=0)) / 2
    v = verts - center
    rz = np.array([[np.cos(az), -np.sin(az), 0], [np.sin(az), np.cos(az), 0], [0, 0, 1]])
    rx = np.array([[1, 0, 0], [0, np.cos(el), -np.sin(el)], [0, np.sin(el), np.cos(el)]])
    v = v @ rz.T @ rx.T

    tri = v[faces]                                    # (F,3,3)
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    light = np.array([-0.35, -0.45, 0.82])
    light /= np.linalg.norm(light)
    shade = 0.28 + 0.72 * np.clip(n @ light, 0, 1)
    rim = 0.10 * np.clip(1 - np.abs(n[:, 2]), 0, 1)

    depth = tri[:, :, 2].mean(axis=1)
    order = np.argsort(depth)

    xy = tri[:, :, :2]
    span = np.abs(xy).max()
    scale = (size * ss * 0.44) / span
    px = (xy[:, :, 0] * scale + size * ss / 2)
    py = (-xy[:, :, 1] * scale + size * ss / 2)

    bg = np.linspace(BG_TOP, BG_BOT, size * ss)[:, None, :].repeat(size * ss, axis=1)
    img = Image.fromarray(bg.astype(np.uint8))
    draw = ImageDraw.Draw(img)
    cols = (ROCK_BASE[None, :] * (shade + rim)[:, None]).clip(0, 255)
    for i in order:
        r, g, b = cols[i]
        draw.polygon([(px[i, 0], py[i, 0]), (px[i, 1], py[i, 1]), (px[i, 2], py[i, 2])],
                     fill=(int(r), int(g), int(b)))
    img = img.filter(ImageFilter.GaussianBlur(0.6 * ss))
    return img.resize((size, size), Image.LANCZOS)


CJK_FONT = r"C:\Windows\Fonts\msyh.ttc"


def font(size: int, bold: bool = False):
    """CJK-capable font (Microsoft YaHei), falling back to bundled default."""
    for path in (r"C:\Windows\Fonts\msyhbd.ttc" if bold else CJK_FONT,
                 r"C:\Windows\Fonts\simhei.ttf"):
        try:
            return ImageFont.truetype(path, size)
        except OSError:
            continue
    return ImageFont.load_default()


def rock_previews(stats: dict) -> list[str]:
    os.makedirs(PREVIEWS, exist_ok=True)
    out = []
    for key in sorted(stats):
        verts, faces = load_obj(os.path.join(MESH_DIR, f"{key}.obj"))
        views = [(35, 22), (-55, 12), (120, 55)]
        tiles = [render(verts, faces, a, e) for a, e in views]
        W = 420 * 3 + 40 * 2
        card = Image.new("RGB", (W + 60, 520), (18, 19, 21))
        for i, t in enumerate(tiles):
            card.paste(t, (30 + i * 460, 60))
        d = ImageDraw.Draw(card)
        s = stats[key]
        d.text((30, 14), f"{key}  ·  {s['triangles']:,} tris  ·  "
                         f"{s['size_m'][0]*1000:.0f} x {s['size_m'][1]*1000:.0f} x "
                         f"{s['size_m'][2]*1000:.0f} mm", fill=(235, 235, 235), font=font(26))
        d.text((30, 470), "Poly Haven CC0  ·  OBJ (Z-up, metres)  ·  three orthographic views",
               fill=(150, 152, 158), font=font(20))
        p = os.path.join(PREVIEWS, f"{key}_preview.png")
        card.save(p)
        out.append(p)
    return out


def contact_sheet(stats: dict) -> str:
    cell_w, cell_h, label_h = 300, 300, 44
    cols = 4
    rows = (len(stats) + cols - 1) // cols
    pad = 18
    W = cols * (cell_w + pad) + pad
    H = 90 + rows * (cell_h + label_h + pad)
    sheet = Image.new("RGB", (W, H), (16, 17, 19))
    d = ImageDraw.Draw(sheet)
    d.text((pad + 2, 22), "Lunar rock meshes — CC0 assets from Poly Haven (OBJ, Z-up)",
           fill=(240, 240, 240), font=font(30))
    d.text((pad + 2, 58), "同一个网格可通过缩放 / 旋转生成不同尺寸与朝向的岩石",
           fill=(150, 152, 158), font=font(20))
    for i, key in enumerate(sorted(stats)):
        r, c = divmod(i, cols)
        x = pad + c * (cell_w + pad)
        y = 90 + r * (cell_h + label_h + pad)
        verts, faces = load_obj(os.path.join(MESH_DIR, f"{key}.obj"))
        tile = render(verts, faces, 35, 22, size=cell_w)
        sheet.paste(tile, (x, y))
        s = stats[key]
        d.rectangle([x, y + cell_h + 6, x + cell_w, y + cell_h + 6 + label_h - 10],
                    outline=(70, 72, 78))
        d.text((x + 8, y + cell_h + 10), f"{key}   {s['triangles']:,} tris",
               fill=(228, 228, 228), font=font(20))
        d.text((x + 8, y + cell_h + 32),
               f"{s['size_m'][0]*1000:.0f} x {s['size_m'][1]*1000:.0f} x {s['size_m'][2]*1000:.0f} mm",
               fill=(150, 152, 158), font=font(16))
    p = os.path.join(DESIGN, "mesh_preview_sheet.png")
    sheet.save(p)
    return p


def texture_stats(path: str) -> dict:
    img = Image.open(path).convert("RGB")
    arr = np.asarray(img, dtype=np.float64)
    mean = arr.reshape(-1, 3).mean(axis=0)
    lum = 0.2126 * arr[..., 0] + 0.7152 * arr[..., 1] + 0.0722 * arr[..., 2]
    mx, mn = arr.max(axis=2), arr.min(axis=2)
    sat = np.where(mx > 0, (mx - mn) / np.maximum(mx, 1e-6), 0)
    return {"size": img.size, "mean_rgb": [round(float(v), 1) for v in mean],
            "mean_lum": round(float(lum.mean()), 1), "lum_std": round(float(lum.std()), 1),
            "mean_sat": round(float(sat.mean()), 3)}


def texture_sheet() -> tuple[str, dict]:
    """Contact sheet with a 1:1 crop (true detail) + a full-tile inset (tiling)."""
    items = sorted(f for f in os.listdir(TEX_DIR) if "_diff_" in f and f.endswith(".jpg"))
    stats = {}
    cols, tile, inset = 4, 400, 96
    rows = (len(items) + cols - 1) // cols
    label_h, pad = 84, 18
    W = cols * (tile + pad) + pad
    H = 104 + rows * (tile + label_h + pad)
    sheet = Image.new("RGB", (W, H), (16, 17, 19))
    d = ImageDraw.Draw(sheet)
    d.text((pad + 2, 24), "Lunar regolith textures - CC0 (Poly Haven 2K / ambientCG 1K)",
           fill=(240, 240, 240), font=font(28))
    d.text((pad + 2, 62), "主图为 100% 原始像素（约 0.35 m 视场），右上为整张贴图缩略；"
                          "同一资源可按 2~4 m 平铺",
           fill=(155, 157, 163), font=font(18))
    for i, name in enumerate(items):
        r, c = divmod(i, cols)
        x = pad + c * (tile + pad)
        y = 104 + r * (tile + label_h + pad)
        path = os.path.join(TEX_DIR, name)
        im = Image.open(path).convert("RGB")
        W0, H0 = im.size
        grow = min(640, W0)
        box = ((W0 - grow) // 2, (H0 - grow) // 2, (W0 + grow) // 2, (H0 + grow) // 2)
        crop = im.crop(box).resize((tile, tile), Image.LANCZOS)
        sheet.paste(crop, (x, y))
        # full tile thumbnail (2x2 tiled) in the corner
        half = inset // 2
        thumb = im.resize((half, half), Image.LANCZOS)
        tiled = Image.new("RGB", (inset, inset))
        for qy in range(2):
            for qx in range(2):
                tiled.paste(thumb, (qx * half, qy * half))
        sheet.paste(tiled, (x + tile - inset - 10, y + 10))
        d.rectangle([x + tile - inset - 10, y + 10, x + tile - 10, y + 10 + inset],
                    outline=(230, 230, 230), width=2)
        stats[name] = texture_stats(path)
        s = stats[name]
        d.rectangle([x, y + tile + 6, x + tile, y + tile + 6 + label_h - 16], outline=(70, 72, 78))
        d.text((x + 8, y + tile + 12), name, fill=(232, 232, 232), font=font(20))
        d.text((x + 8, y + tile + 40),
               f"{s['size'][0]}px  lum {s['mean_lum']:.0f} (sd {s['lum_std']:.0f})  "
               f"sat {s['mean_sat']:.2f}",
               fill=(150, 152, 158), font=font(16))
        d.text((x + 8, y + tile + 62), f"RGB {s['mean_rgb']}", fill=(110, 112, 118), font=font(14))
    p = os.path.join(DESIGN, "texture_preview_sheet.png")
    sheet.save(p)
    return p, stats


def main() -> int:
    with open(os.path.join(MESH_DIR, "_mesh_stats.json"), encoding="utf-8") as fh:
        stats = json.load(fh)
    rock_previews(stats)
    print("rock previews ok")
    print("contact sheet:", contact_sheet(stats))
    p, tstats = texture_sheet()
    print("texture sheet:", p)
    with open(os.path.join(DESIGN, "_texture_stats.json"), "w", encoding="utf-8") as fh:
        json.dump(tstats, fh, indent=2)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
