"""Build the week-13 report deck (PPTX) from the generated figures.

Output: docs/第13周月面环境汇报.pptx
"""
from __future__ import annotations

import os

from PIL import Image
from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.text import PP_ALIGN
from pptx.oxml.ns import qn
from pptx.util import Emu, Inches, Pt

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ENV = os.path.join(ROOT, "environments")
DESIGN = os.path.join(ENV, "design")
REFS = os.path.join(ENV, "research", "lunar_references")
OUT = os.path.join(ROOT, "docs", "第13周月面环境汇报.pptx")

BG = RGBColor(18, 19, 23)
CARD = RGBColor(28, 30, 36)
INK = RGBColor(240, 240, 242)
DIM = RGBColor(160, 162, 170)
CYAN = RGBColor(96, 220, 255)
AMBER = RGBColor(255, 186, 92)
GREEN = RGBColor(120, 235, 170)
FONT = "Microsoft YaHei"

W, H = 13.333, 7.5


def set_font(run, size=18, bold=False, color=INK, name=FONT):
    run.font.size = Pt(size)
    run.font.bold = bold
    run.font.color.rgb = color
    run.font.name = name
    rPr = run.font._rPr
    for tag in ("a:ea", "a:cs"):
        el = rPr.find(qn(tag))
        if el is None:
            el = rPr.makeelement(qn(tag), {})
            rPr.append(el)
        el.set("typeface", name)


def textbox(slide, x, y, w, h, align=PP_ALIGN.LEFT):
    tb = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = tb.text_frame
    tf.word_wrap = True
    tf.paragraphs[0].alignment = align
    return tf


def para(tf, text, size=18, bold=False, color=INK, space_before=6, first=False,
         align=PP_ALIGN.LEFT):
    p = tf.paragraphs[0] if first else tf.add_paragraph()
    p.alignment = align
    p.space_before = Pt(space_before)
    r = p.add_run()
    r.text = text
    set_font(r, size, bold, color)
    return p


def rect(slide, x, y, w, h, fill=CARD, line=None):
    from pptx.enum.shapes import MSO_SHAPE
    shp = slide.shapes.add_shape(MSO_SHAPE.ROUNDED_RECTANGLE, Inches(x), Inches(y),
                                 Inches(w), Inches(h))
    shp.fill.solid()
    shp.fill.fore_color.rgb = fill
    if line is None:
        shp.line.fill.background()
    else:
        shp.line.color.rgb = line
        shp.line.width = Pt(1)
    shp.shadow.inherit = False
    return shp


def blank(prs):
    s = prs.slides.add_slide(prs.slide_layouts[6])
    bg = s.shapes.add_shape(1, 0, 0, prs.slide_width, prs.slide_height)
    bg.fill.solid()
    bg.fill.fore_color.rgb = BG
    bg.line.fill.background()
    return s


def header(slide, kicker, title):
    tf = textbox(slide, 0.62, 0.34, 11.6, 0.4)
    para(tf, kicker.upper(), 13, True, CYAN, first=True)
    tf2 = textbox(slide, 0.62, 0.66, 11.9, 0.75)
    para(tf2, title, 30, True, INK, first=True)


def picture_fit(slide, path, x, y, w, h, border=True):
    """Insert picture contained in the box, centred."""
    with Image.open(path) as im:
        iw, ih = im.size
    scale = min(w / iw, h / ih)
    pw, ph = iw * scale, ih * scale
    left = x + (w - pw) / 2
    top = y + (h - ph) / 2
    pic = slide.shapes.add_picture(path, Inches(left), Inches(top), Inches(pw), Inches(ph))
    if border:
        pic.line.color.rgb = RGBColor(60, 62, 70)
        pic.line.width = Pt(1)
    return pic


def picture_cover(slide, path, x, y, w, h):
    """Insert a picture cropped (centre) to fill the exact box - no letterboxing."""
    cache = os.path.join(ROOT, "_pptx_cache")
    os.makedirs(cache, exist_ok=True)
    with Image.open(path) as im:
        im = im.convert("RGB")
        iw, ih = im.size
        target = w / h
        if iw / ih > target:
            nw = int(ih * target)
            box = ((iw - nw) // 2, 0, (iw + nw) // 2, ih)
        else:
            nh = int(iw / target)
            box = (0, (ih - nh) // 2, iw, (ih + nh) // 2)
        crop = im.crop(box).resize((int(w * 220), int(h * 220)), Image.LANCZOS)
        out = os.path.join(cache, os.path.basename(path).replace(".jpg", "_crop.jpg"))
        crop.save(out, "JPEG", quality=90)
    pic = slide.shapes.add_picture(out, Inches(x), Inches(y), Inches(w), Inches(h))
    pic.line.color.rgb = RGBColor(60, 62, 70)
    pic.line.width = Pt(1)
    return pic


def bullets(slide, x, y, w, items, size=17, gap=10):
    tf = textbox(slide, x, y, w, 5.2)
    for i, (txt, colour) in enumerate(items):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.space_before = Pt(gap)
        r = p.add_run()
        r.text = "· "
        set_font(r, size, True, AMBER if colour is None else colour)
        r2 = p.add_run()
        r2.text = txt
        set_font(r2, size, False, INK)


def table(slide, x, y, w, data, col_w, size=14, header_size=15):
    rows, cols = len(data), len(data[0])
    shape = slide.shapes.add_table(rows, cols, Inches(x), Inches(y), Inches(w),
                                   Inches(0.42 * rows))
    tbl = shape.table
    for i, cw in enumerate(col_w):
        tbl.columns[i].width = Inches(cw)
    for r, row in enumerate(data):
        for c, val in enumerate(row):
            cell = tbl.cell(r, c)
            cell.text = ""
            cell.fill.solid()
            cell.fill.fore_color.rgb = RGBColor(34, 36, 43) if r == 0 else (
                RGBColor(24, 26, 31) if r % 2 else RGBColor(28, 30, 36))
            cell.margin_left = Inches(0.08)
            cell.margin_right = Inches(0.06)
            cell.margin_top = Inches(0.03)
            cell.margin_bottom = Inches(0.03)
            p = cell.text_frame.paragraphs[0]
            run = p.add_run()
            run.text = str(val)
            set_font(run, header_size if r == 0 else size, r == 0,
                     AMBER if r == 0 else INK)


def main() -> int:
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    prs = Presentation()
    prs.slide_width = Inches(W)
    prs.slide_height = Inches(H)

    # ---------------------------------------------------------------- 1 title
    s = blank(prs)
    picture_fit(s, os.path.join(DESIGN, "scene_layout.png"), 0, 0, W, H, border=False)
    overlay = s.shapes.add_shape(1, 0, 0, prs.slide_width, prs.slide_height)
    overlay.fill.solid()
    overlay.fill.fore_color.rgb = RGBColor(10, 11, 14)
    overlay.line.fill.background()
    _srgb = overlay.fill._xPr.find(qn("a:solidFill")).find(qn("a:srgbClr"))
    alpha = _srgb.makeelement(qn("a:alpha"), {"val": "62000"})
    _srgb.append(alpha)
    tf = textbox(s, 0.9, 1.5, 11.4, 1.0)
    para(tf, "LUNAR CARGO ROVER · WEEK 13", 16, True, CYAN, first=True)
    tf = textbox(s, 0.9, 2.05, 11.6, 2.2)
    para(tf, "月面环境资源调研与场景设计", 52, True, INK, first=True)
    para(tf, "真实月面调研 · 开源项目调研 · 三维岩石与月壤纹理 · 30×20 m 场景布局", 22,
         False, DIM, space_before=10)
    tf = textbox(s, 0.9, 5.55, 11.4, 1.0)
    para(tf, "负责人：E · 环境仿真 ｜ 分支：feature/lunar-environment ｜ 2026-12", 16,
         False, INK, first=True)
    para(tf, "所有资源：Poly Haven CC0 · ambientCG CC0 · NASA 公共领域", 15, False, DIM,
         space_before=4)

    # ------------------------------------------------------------- 2 overview
    s = blank(prs)
    header(s, "Overview", "本周任务与交付概览")
    cards = [
        ("真实月面调研", "6 项视觉特征 + 11 项参数速查表 + 10 张 NASA 参考照片", CYAN),
        ("开源项目调研", "7 个：网络检索 4 + 本地复核 3", CYAN),
        ("三维岩石", "7 种 CC0 网格（OBJ，Z-up，3.3k–18.7k 面）", AMBER),
        ("月壤纹理", "6 种 Poly Haven 2K + 2 种 ambientCG 碎石", AMBER),
        ("场景布局", "30×20 m，44 块岩石（10/16/18）+ 碎石 61 颗，路线 24.6 m", GREEN),
        ("清单与许可", "28 条资源、来源/作者/许可齐全、校验通过", GREEN),
    ]
    for i, (title, body, col) in enumerate(cards):
        cx = 0.62 + (i % 3) * 4.12
        cy = 1.72 + (i // 3) * 1.72
        rect(s, cx, cy, 3.86, 1.52)
        tf = textbox(s, cx + 0.22, cy + 0.16, 3.4, 1.2)
        para(tf, title, 19, True, col, first=True)
        para(tf, body, 14, False, DIM, space_before=6)
    tf = textbox(s, 0.62, 5.36, 12.0, 1.4)
    para(tf, "已按 models/rover.xml 提供可运行月面场景，并在 MuJoCo 3.17.0 中完成编译、静置、"
                    "直线行驶与 LiDAR 射线验证（nq=26 / nu=12）。", 16, False, INK, first=True)
    para(tf, "交付目录：environments/ ｜ 复现脚本：tools/ ｜ PR 说明：PULL_REQUEST.md", 15,
         False, DIM, space_before=6)

    # --------------------------------------------------------- 3 real surface
    s = blank(prs)
    header(s, "Research 01", "真实月面环境：6 个关键视觉事实")
    facts = [
        ("0.07–0.13", "月海几何反照率", "深灰略褐，sRGB ≈ #5C5951–#6E6A60；高地 0.15–0.34 更亮"),
        ("70 µm", "月壤中值粒径", "棱角状细颗粒，10–20% 细于 20 µm，脚印/车辙边缘锐利"),
        ("0.1–1 块/m²", "≥10 cm 岩石丰度", "整体稀疏、成簇、坑缘富集 5–10 倍；大型漂砾 >1 m"),
        ("5°–15°", "着陆时太阳高度角", "规划要求 ≤20°，阴影长度 L = h/tanα ≈ 5–11 倍高度"),
        ("2.4 km", "地平线距离", "R=1737 km，d=√(2Rh+h²)；远山锯齿剪影、无空气透视"),
        ("#000000", "天空颜色", "无大气散射，纯黑天空、锐利月平线、无雾霾"),
    ]
    for i, (num, label, note) in enumerate(facts):
        cx = 0.62 + (i % 3) * 4.12
        cy = 1.66 + (i // 3) * 2.42
        rect(s, cx, cy, 3.86, 2.18)
        tf = textbox(s, cx + 0.22, cy + 0.14, 3.4, 1.9)
        para(tf, num, 34, True, AMBER, first=True)
        para(tf, label, 16, True, INK, space_before=2)
        para(tf, note, 13, False, DIM, space_before=6)
    para(textbox(s, 0.62, 6.66, 12.0, 0.5),
         "来源：NASA / NTRS / LPI / ALSJ，详见 environments/research/lunar_environment.md", 13,
         False, DIM, first=True)

    # ------------------------------------------------------------- 4 refs
    s = blank(prs)
    header(s, "Research 02", "10 张 NASA 参考照片：从真实月面提取视觉规则")
    shots = [
        ("02_apollo_as11-40-5903.jpg", "02 · 低太阳角长阴影（10.6°）", "阴影锐利、亮度对比极强"),
        ("04_apollo_as11-40-5931.jpg", "04 · 岩石稀疏成簇散布", "5–40 cm 碎块，非等间距"),
        ("05_apollo_as11-40-5954.jpg", "05 · 撞击坑缘碎石堆", "坑缘岩块富集、尺寸更大"),
        ("07_apollo_as15-85-11451.jpg", "07 · 远山剪影与月球车辙", "无雾霾、无空气透视"),
    ]
    for i, (fname, cap, note) in enumerate(shots):
        cx = 0.52 + (i % 2) * 4.15
        cy = 1.44 + (i // 2) * 2.62
        picture_cover(s, os.path.join(REFS, fname), cx, cy, 3.9, 2.05)
        tf = textbox(s, cx, cy + 2.07, 3.9, 0.52)
        para(tf, cap, 12.5, True, INK, first=True)
        para(tf, note, 11.5, False, DIM, space_before=1)
    rect(s, 9.05, 1.44, 3.8, 5.55)
    tf = textbox(s, 9.26, 1.6, 3.4, 5.2)
    para(tf, "被采用的 6 条视觉规则", 16, True, CYAN, first=True)
    for txt in ["地面：低对比细颗粒 + 微坑",
                "岩石：棱角、三档尺寸、成簇非等距",
                "光照：12°–15° 单方向硬光，长阴影",
                "天空：纯黑，不加渐变与雾效",
                "远景：灰色山脊剪影贴地平线",
                "材质：岩石低饱和、覆薄尘、弱高光"]:
        para(tf, "· " + txt, 13, False, INK, space_before=9)
    para(tf, "全部 10 张见 research/lunar_references/", 11, False, DIM, space_before=12)

    # ------------------------------------------------------------- 5 rocks
    s = blank(prs)
    header(s, "Assets 01", "三维岩石：7 种 CC0 网格（OBJ，Z-up，米制）")
    picture_fit(s, os.path.join(DESIGN, "mesh_preview_sheet.png"), 0.5, 1.36, 8.5, 5.3,
                border=False)
    tf = textbox(s, 9.2, 1.5, 3.7, 5.4)
    para(tf, "说明", 17, True, CYAN, first=True)
    for txt in ["原始网格仅 5–25 cm，需按目标高度缩放（×1.4–×17）",
                "场景中三档：0.72–1.31 / 0.43–0.65 / 0.13–0.23 m",
                "OBJ 已由 glTF 转 Z-up、保留 UV/法线",
                "提供 MTL + 1K 漫反射贴图，可直接进 MJCF",
                "rock_01 为摄影测量网格，碰撞建议用凸包"]:
        para(tf, "· " + txt, 13.5, False, INK, space_before=10)
    para(tf, "预览图：三视角正交渲染（design/mesh_preview_sheet.png）", 12, False, DIM,
         space_before=14)

    # ---------------------------------------------------------- 6 textures
    s = blank(prs)
    header(s, "Assets 02", "月壤纹理：6 种 Poly Haven 2K + 2 种 ambientCG 碎石")
    picture_fit(s, os.path.join(DESIGN, "texture_preview_sheet.png"), 0.45, 1.34, 7.4, 5.55,
                border=False)
    tf = textbox(s, 8.15, 1.5, 4.7, 5.4)
    para(tf, "推荐用法", 17, True, CYAN, first=True)
    for txt in ["默认地面：lunar_ground_02（颗粒感最强）",
                "平坦基底：lunar_ground_01；备选 03 / 04",
                "细节层：lunar_dust_01（0.37 m 平铺，做脚印区）",
                "碎石层：lunar_gravel_01/02，需降饱和 + 压暗",
                "实测：亮度 120–132、饱和度 0.12–0.14，与月海反照率一致",
                "texrepeat 8×6 可覆盖 30×20 m 地面"]:
        para(tf, "· " + txt, 13.5, False, INK, space_before=10)

    # -------------------------------------------------- 7 open source projects
    s = blank(prs)
    header(s, "Research 03", "开源月面仿真项目：只取素材，不取平台")
    data = [
        ["项目", "平台", "地形 / 场景方式", "可复用素材", "许可"],
        ["space_robotics_gz_envs", "Gazebo", "程序化噪声地形 + Geometry Nodes 岩石", "地形/岩石 SDF、生成管线", "MIT/Apache-2.0，资产 CC0"],
        ["Space ROS lunar_terrain", "Gazebo Sim", "NASA LOLA DEM（南极 Shackleton）", "DEM、月壤纹理、world SDF", "Apache-2.0"],
        ["MoonSim", "MuJoCo + UE5", "64 个地形 mesh + 纹理合成", "地形库（未确认公开）", "待确认"],
        ["coppeliasim_lunar_terrain", "CoppeliaSim", "手工场景 + 岩石 STL 导入", "岩石 STL、Beresheet", "CC BY（岩石/模型）"],
    ]
    table(s, 0.62, 1.62, 12.1, data, [2.75, 1.6, 3.5, 2.55, 2.3], size=13.5)
    tf = textbox(s, 0.62, 4.55, 12.1, 2.4)
    para(tf, "结论", 17, True, CYAN, first=True)
    para(tf, "· 四个项目均未提供 2D LiDAR / ICP 管线，定位与回轨仍需本项目自行实现。", 15, False, INK, space_before=8)
    para(tf, "· 两个 Gazebo 项目依赖真实 DEM 或程序化起伏地形，与本项目“水平地面”要求相反；"
             "CoppeliaSim 岩石为 CC BY，需署名；MoonSim 资产未确认公开。", 15, False, INK, space_before=6)
    para(tf, "· 本项目选择 Poly Haven Moon Rock（CC0）作为岩石来源：真实扫描质感、无署名负担、可直接转 OBJ。", 15, False, INK, space_before=6)
    para(tf, "· 另有 3 个已下载到本地逐文件复核的项目（AsterLab / RILLE / HelionX），见下页。", 15, False, CYAN, space_before=8)

    # ------------------------------------------- 7.5 local review slide
    s = blank(prs)
    header(s, "Research 04", "本地下载复核：3 个 MuJoCo / 浏览器月面项目")
    data = [
        ["项目", "平台", "许可（已核验）", "可复用内容 / 结论"],
        ["AsterLab", "MuJoCo + 自研控制台", "Apache-2.0（无 NOTICE）",
         "skybox / headlight / haze / 平行光的 MJCF 写法；月面贴图自述为占位画面，不采用"],
        ["RILLE", "MuJoCo（CPU/CUDA）+ Isaac Sim", "MIT；DEM 为 CC BY 4.0",
         "2 片 2.4 m 合成地形瓦片 + rover profiles（MIT）→ 已采纳为导入测试样例"],
        ["HelionX", "Three.js + MuJoCo 3.16 WASM", "MIT；素材来源未标注",
         "lunasynth 式陨石坑合成方法；Apollo LM / 夜空图许可不明，不采用"],
    ]
    table(s, 0.62, 1.55, 12.1, data, [1.55, 2.75, 2.9, 4.9], size=12.5, header_size=13)
    tf = textbox(s, 0.62, 4.25, 6.0, 2.6)
    para(tf, "已落地", 16, True, GREEN, first=True)
    para(tf, "· environments/assets/reference/riLLE_terrain_demo/（MIT，SHA256 与项目 manifest 一致）",
         13.5, False, INK, space_before=8)
    para(tf, "· environments/design/mjcf_environment_reference.md（参数对照表 + 可直接套用的 MJCF 片段）",
         13.5, False, INK, space_before=6)
    para(tf, "· environments/research/local_projects_review.md（逐文件复核记录）",
         13.5, False, INK, space_before=6)
    tf = textbox(s, 6.9, 4.25, 5.9, 2.6)
    para(tf, "取舍原则", 16, True, AMBER, first=True)
    para(tf, "· 只取“写法与参数”，不取许可不清的素材", 13.5, False, INK, space_before=8)
    para(tf, "· AsterLab 月面贴图是随机种子占位图，不作月壤纹理", 13.5, False, INK, space_before=6)
    para(tf, "· HelionX 的 Apollo LM glb 无版权元数据，不进入公共仓库", 13.5, False, INK, space_before=6)

    # ------------------------------------------------------------- 8 layout
    s = blank(prs)
    picture_fit(s, os.path.join(DESIGN, "scene_layout.png"), 0.28, 0.3, 12.78, 6.9,
                border=False)

    # --------------------------------------------------------- 9 layout rules
    s = blank(prs)
    header(s, "Design", "布局设计：为 2D LiDAR 与回轨实验服务")
    picture_fit(s, os.path.join(DESIGN, "lidar_height_section.png"), 0.45, 1.4, 8.6, 5.45,
                border=False)
    rect(s, 9.25, 1.45, 3.6, 5.4)
    tf = textbox(s, 9.44, 1.6, 3.25, 5.05)
    para(tf, "关键约束", 17, True, CYAN, first=True)
    for txt in ["车顶 1.125 m 扫描面 → 岩石 ≥1.38 m 才参与定位",
                "10 块大型（1.31–1.90 m）可被车顶平面探测",
                "车尾 0.390 m 平面可探测 26 块（大型+中型）",
                "岩石距路径中心线 ≥4.2 m，不阻挡路线",
                "走廊两侧 ±3.2 m 无碰撞体 → 可偏 2 m 回轨",
                "成簇 + 随机间距 0.81–3.65 m，避免 ICP 歧义"]:
        para(tf, "· " + txt, 13, False, INK, space_before=9)

    # --------------------------------------------------------- 10 catalog
    s = blank(prs)
    header(s, "Delivery", "资源清单、许可与完整性校验")
    data = [
        ["资源类别", "数量", "来源 / 许可", "体积", "校验结果"],
        ["三维岩石网格", "7 种", "Poly Haven / CC0 1.0", "≈8 MB", "索引有效、无开口边、MTL+贴图齐备"],
        ["岩石原始模型", "7 包", "Poly Haven / CC0 1.0", "≈12 MB", "glTF 可再导出 STL/FBX"],
        ["月壤与碎石纹理", "6 + 2 种", "Poly Haven / ambientCG · CC0", "≈20 MB", "20 个文件均可解码"],
        ["参考照片", "10 张", "NASA / 公共领域", "≈4.6 MB", "均可解码，附来源与要点"],
        ["布局与文档", "12 个", "本项目（原创）", "≈5 MB", "布局 CSV 与图一致"],
        ["可运行 MJCF", "3 个", "本项目 + models/rover.xml", "≈40 KB", "结构检查通过（见 scene_xml_check.md）"],
    ]
    table(s, 0.62, 1.66, 12.1, data, [2.6, 1.35, 3.2, 1.45, 3.5], size=13.5)
    tf = textbox(s, 0.62, 4.75, 6.0, 1.6)
    para(tf, "体积控制", 16, True, AMBER, first=True)
    para(tf, "· 仅下载 1K/2K 纹理与低面数网格，未上传素材整包", 13.5, False, INK, space_before=6)
    para(tf, "· environments/ 合计 ≈ 53 MB", 13.5, False, INK, space_before=4)
    tf = textbox(s, 6.9, 4.75, 5.9, 1.6)
    para(tf, "许可核查", 16, True, AMBER, first=True)
    para(tf, "· 全部为 CC0 或公共领域，可修改、可再分发", 13.5, False, INK, space_before=6)
    para(tf, "· 未采用 Sketchfab 等需逐件核查许可的资源", 13.5, False, INK, space_before=4)

    # --------------------------------------------- 10.5 runtime validation
    s = blank(prs)
    header(s, "Runtime", "MuJoCo 运行时验证：编译、行驶与 LiDAR 射线")
    data = [
        ["验证项", "结果"],
        ["编译规模", "nbody 59 / ngeom 68 / nmesh 44 / nq 26 / nu 12"],
        ["静置 2 s（零控制）", "高度 0.320 → 0.320 m（下沉 < 0.1 mm），roll/pitch ≈ 0°，14 个接触"],
        ["直行 5 s（6 轮 0.3 m/s）", "前进 1.45 m（0.29 m/s），横向漂移 < 0.1 cm，航向变化 ≈ 0°"],
        ["车顶 LiDAR 1.125 m", "起点/中段/终点前命中 53 / 111 / 94 条，最近 4.35–5.84 m"],
        ["车尾 LiDAR 0.390 m", "命中 78 / 146 / 109 条，最近 4.41–4.74 m"],
    ]
    table(s, 0.62, 1.55, 7.55, data, [2.25, 5.3], size=12.5, header_size=13)
    tf = textbox(s, 8.45, 1.55, 4.4, 5.4)
    para(tf, "验证方式与限制", 16, True, CYAN, first=True)
    for txt in ["MuJoCo 3.17.0；验证版 scene_physics_check.xml（去掉外观 STL，碰撞/关节/执行器/LiDAR 与完整场景一致）",
                "完整场景仍需 models/assets/*.stl（组长提供），本工作区缺少，未编译完整场景",
                "该 wheel 无 Renderer（无 OpenGL），离屏渲染不可用，画面请用桌面端 viewer",
                "该 wheel 只接受 PNG 纹理（JPEG 报 unsupported content type），已生成 PNG 场景纹理",
                "未改动的 models/rover.xml + flat.xml（去外观网格副本）同样编译通过、静置 0.320 m 稳定",
                "复跑：prepare_mujoco_textures → build_scene_xml → validate_scene_mujoco"]:
        para(tf, "· " + txt, 12.5, False, INK, space_before=9)
    para(tf, "结果文件：design/mujoco_validation.md", 11.5, False, DIM, space_before=12)

    # ------------------------------------------------------- 11 progress/risk
    s = blank(prs)
    header(s, "Status", "P0 验收对照与需要协助的事项")
    tf = textbox(s, 0.62, 1.55, 6.15, 5.3)
    para(tf, "P0 完成情况", 17, True, GREEN, first=True)
    for txt in ["真实月面视觉特征调研（含 10 张参考图）",
                "开源仿真项目调研（4 个）",
                "7 种岩石网格 + 8 种地面纹理",
                "网格完整性 / 可预览校验通过",
                "30×20 m 俯视布局图（起点、终点、岩石、行驶区域）",
                "资源清单、来源与许可说明",
                "按仓库结构整理，待推送 feature 分支"]:
        para(tf, "✔ " + txt, 14.5, False, INK, space_before=8)
    tf = textbox(s, 7.0, 1.55, 5.8, 5.3)
    para(tf, "需要组长 / 传感器负责人协助", 17, True, AMBER, first=True)
    for txt in ["确认 LiDAR 安装高度（当前按 0.38 m 设计）",
                "确认正式机器人尺寸与场景缩放比例",
                "MJCF 编写、网格导入与凸包碰撞设置",
                "标准轨迹生成与地面轨迹可视化",
                "远景 skybox（可选）与最终视觉调优"]:
        para(tf, "· " + txt, 14.5, False, INK, space_before=8)
    para(tf, "风险：若 LiDAR 高度改变，岩石高度分级需重算（脚本参数化，可 1 分钟重出图）", 13,
         False, DIM, space_before=14)

    # ------------------------------------------------------------- 12 next
    s = blank(prs)
    header(s, "Next", "下一步与仓库交付")
    tf = textbox(s, 0.62, 1.6, 6.2, 4.8)
    para(tf, "本周收尾", 17, True, CYAN, first=True)
    for txt in ["推送 feature/lunar-environment 分支并创建 PR",
                "补充 docs/ 汇报材料与本 PPT",
                "根据组长反馈调整场景尺寸与岩石密度"]:
        para(tf, "· " + txt, 15, False, INK, space_before=10)
    tf = textbox(s, 0.62, 4.2, 6.2, 2.4)
    para(tf, "下周（P1/P2）", 17, True, CYAN, first=True)
    for txt in ["与传感器负责人复核扫描高度",
                "与组长共同微调岩石布局",
                "补充远景山体 / 地平线背景板",
                "协助 MJCF 搭建与视觉调优"]:
        para(tf, "· " + txt, 15, False, INK, space_before=8)

    rect(s, 7.1, 1.62, 5.65, 4.9)
    tf = textbox(s, 7.35, 1.8, 5.15, 4.5)
    para(tf, "交付清单", 17, True, GREEN, first=True)
    for txt in ["environments/README.md — 资源组织与使用说明",
                "environments/assets/ — 岩石 OBJ + 纹理",
                "environments/assets/reference/ — RILLE 地形样例（导入测试）",
                "environments/*.xml — flat / rocks / 完整场景 MJCF",
                "environments/research/ — 月面与项目调研",
                "environments/design/ — 布局图、清单、许可",
                "docs/第13周月面环境汇报.pptx — 本材料",
                "tools/ — 全部生成脚本（可复现）"]:
        para(tf, "· " + txt, 13.5, False, INK, space_before=10)

    prs.save(OUT)
    print("saved", OUT, len(prs.slides.__iter__.__self__._sldIdLst), "slides")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
