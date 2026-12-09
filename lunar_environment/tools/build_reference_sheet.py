"""Select the NASA reference photos, copy them into the repository and build a
captioned contact sheet.

The photos come from NASA's public image library (images-assets.nasa.gov) and are
public domain / free of known copyright (see NASA media usage guidelines).
They are used **only as visual references** for the environment design, not as
scene textures.

Usage:
    python tools/build_reference_sheet.py
"""
from __future__ import annotations

import json
import os
import shutil

from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STAGE = os.path.join(ROOT, "_nasa_stage")
OUT = os.path.join(ROOT, "environments", "research", "lunar_references")

REFS = [
    ("01", "as11-40-5878", "Apollo 11 · 月壤上的靴印特写",
     "细粒月壤被压实后仍能保持清晰的鞋纹，说明月壤内聚力强、颗粒棱角分明；"
     "地面纹理应表现细小颗粒与凹坑，而非平滑色块。"),
    ("02", "as11-40-5903", "Apollo 11 · 低太阳角下的长阴影",
     "太阳高度角约 10.6°，约 1.8 m 高的人影被拉长到 8 m 以上；阴影边缘锐利、"
     "明暗对比极强 → 场景应使用单方向硬光源与低角度平行光。"),
    ("03", "as11-40-5874", "Apollo 11 · 登月舱旁的水平月面与脚印带",
     "大面积平坦月面上散布细碎坑洼与脚印，远处地平线平直 → 本项目采用水平地面是合理的。"),
    ("04", "as11-40-5931", "Apollo 11 · 岩石散布与行进痕迹",
     "岩石在平坦月面上呈稀疏、不规则、成簇分布，单块直径多在 5–40 cm；"
     "可据此设定中小型岩石的密度与间距（不采用等间距阵列）。"),
    ("05", "as11-40-5954", "Apollo 11 · 小坑与坑缘碎石堆",
     "撞击坑边缘岩块明显富集、尺寸更大，坑内因低太阳角整片处于阴影 → "
     "岩石应沿局部“地质特征”成簇，而不是均匀撒点。"),
    ("06", "as14-64-9099", "Apollo 14 · 高地亮灰月壤与巨石带",
     "高地月壤明显更亮，岩块棱角分明、尺寸可达 1 m 以上 → 可作为大型岩石的形状与"
     "灰度参考（Our rock_01/rock_02 与之相似）。"),
    ("07", "as15-85-11451", "Apollo 15 · 月球车与 Hadley Delta 斜坡",
     "远处山脊呈锯齿状剪影、无雾霾、无空气透视；坡面因低太阳角出现大面积阴影 → "
     "背景板可用黑色天空 + 灰色山脊剪影，不需要雾效。"),
    ("08", "as15-88-11866", "Apollo 15 · 登月舱、月球车与远山轮廓",
     "密集脚印与车辙在地面上形成高对比纹理；远山轮廓位于地平线附近 → "
     "地平线附近可放置低调的远山背景板（可选资源）。"),
    ("09", "as16-113-18339", "Apollo 16 · 高地月面与月尘覆盖的岩块",
     "高地月面反照率较高（偏亮灰），岩石表面常覆盖一层细尘，边缘发亮 → "
     "岩石材质应低饱和、略带粉尘感，避免高光过强。"),
    ("10", "as11-44-6552", "Apollo 11 · 月平线之上的地球与纯黑天空",
     "无大气散射，天空为纯黑，仅在月平线处出现锐利边界 → 背景色取 #000000，"
     "不添加天空渐变或雾霾。"),
]


def font(size: int, bold: bool = False):
    for p in ((r"C:\Windows\Fonts\msyhbd.ttc" if bold else r"C:\Windows\Fonts\msyh.ttc"),
              r"C:\Windows\Fonts\simhei.ttf"):
        try:
            return ImageFont.truetype(p, size)
        except OSError:
            continue
    return ImageFont.load_default()


def wrap(draw, text, fnt, max_w):
    lines, line = [], ""
    for ch in text:
        if draw.textlength(line + ch, font=fnt) > max_w:
            lines.append(line)
            line = ch
        else:
            line += ch
    if line:
        lines.append(line)
    return lines


def main() -> int:
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(STAGE, "_download_report.json"), encoding="utf-8") as fh:
        report = json.load(fh)

    entries = []
    for idx, nasa_id, title, note in REFS:
        src = os.path.join(STAGE, f"{nasa_id}.jpg")
        if not os.path.exists(src):
            print("missing", nasa_id)
            continue
        name = f"{idx}_apollo_{nasa_id}.jpg"
        dst = os.path.join(OUT, name)
        shutil.copyfile(src, dst)
        rec = report.get(nasa_id, {})
        entries.append({
            "file": name,
            "nasa_id": nasa_id,
            "title": title,
            "note": note,
            "px": rec.get("saved_px"),
            "orig_px": rec.get("orig_px"),
            "orig_url": rec.get("orig_url",
                                f"https://images-assets.nasa.gov/image/{nasa_id}/{nasa_id}~orig.jpg"),
            "bytes": os.path.getsize(dst),
        })

    with open(os.path.join(OUT, "_references.json"), "w", encoding="utf-8") as fh:
        json.dump(entries, fh, indent=2, ensure_ascii=False)

    # ---- contact sheet ------------------------------------------------------
    cols, tile, pad = 2, 560, 26
    text_h = 150
    rows = (len(entries) + cols - 1) // cols
    W = cols * (tile + pad) + pad
    H = 120 + rows * (tile + text_h + pad)
    sheet = Image.new("RGB", (W, H), (14, 15, 17))
    d = ImageDraw.Draw(sheet)
    d.text((pad + 4, 26), "真实月面参考照片 — NASA 公共领域（Apollo 任务）",
           fill=(240, 240, 242), font=font(34, True))
    d.text((pad + 4, 72), "用于月壤颜色、岩石形态、光照阴影与地平线视觉参考，不作为场景贴图使用",
           fill=(160, 162, 168), font=font(20))
    for i, e in enumerate(entries):
        r, c = divmod(i, cols)
        x = pad + c * (tile + pad)
        y = 120 + r * (tile + text_h + pad)
        im = Image.open(os.path.join(OUT, e["file"])).convert("RGB")
        im = im.resize((tile, tile), Image.LANCZOS)
        sheet.paste(im, (x, y))
        d.rectangle([x, y, x + tile, y + tile], outline=(70, 72, 78), width=2)
        d.text((x + 4, y + tile + 8), e["title"], fill=(236, 236, 238), font=font(21, True))
        body = wrap(d, e["note"], font(17), tile)
        for k, line in enumerate(body[:5]):
            d.text((x + 4, y + tile + 38 + k * 22), line, fill=(158, 160, 166), font=font(17))
    p = os.path.join(OUT, "lunar_reference_sheet.png")
    sheet.save(p)
    print("references:", len(entries), "->", p)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
