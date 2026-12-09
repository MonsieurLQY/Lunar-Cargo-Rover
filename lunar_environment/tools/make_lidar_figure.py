"""Draw the LiDAR-height / rock-height section diagram for the mechanical model.

Three scan planes come from models/rover.xml + sensors/mounts.xml:
  * roof navigation 2D LiDAR   Z = 1.125 m (360 deg, horizontal)
  * front-down LiDAR           Z = 1.070 m, pitched 30 deg down
  * rear 2D LiDAR              Z = 0.390 m (horizontal, -X)

Output: environments/design/lidar_height_section.png
"""
from __future__ import annotations

import math
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "environments", "design", "lidar_height_section.png")

W, H = 1800, 1180
GROUND_Y = 800
X0, X1 = 90, 1710
PXM = (X1 - X0) / 6.0            # px per metre (6 m across)

BG = (16, 17, 19)
INK = (238, 238, 240)
DIM = (158, 160, 166)
CYAN = (96, 220, 255)
AMBER = (255, 176, 78)
GREEN = (120, 235, 170)
RED = (255, 122, 108)


def font(size, bold=False):
    for p in ((r"C:\Windows\Fonts\msyhbd.ttc" if bold else r"C:\Windows\Fonts\msyh.ttc"),
              r"C:\Windows\Fonts\simhei.ttf"):
        try:
            return ImageFont.truetype(p, size)
        except OSError:
            continue
    return ImageFont.load_default()


def rough_rock(rng, cx, base_y, height_m, width_m):
    h, w = height_m * PXM, width_m * PXM
    pts = []
    for i in range(15):
        ang = math.pi * i / 14
        rx = w / 2 * (0.70 + 0.38 * rng.random())
        ry = h * (0.55 + 0.5 * rng.random())
        pts.append((cx - math.cos(ang) * rx, base_y - math.sin(ang) ** 0.8 * ry))
    pts += [(cx + w / 2, base_y), (cx - w / 2, base_y)]
    return pts


def y_of(z):
    return GROUND_Y - z * PXM


def main() -> int:
    img = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(img)
    for y in range(0, GROUND_Y):
        k = y / GROUND_Y
        d.line([(0, y), (W, y)], fill=(int(16 + 10 * k), int(17 + 11 * k), int(19 + 13 * k)))
    d.rectangle([0, GROUND_Y, W, H], fill=(46, 44, 41))
    for y in range(GROUND_Y, H):
        k = (y - GROUND_Y) / (H - GROUND_Y)
        d.line([(0, y), (W, y)], fill=(int(52 - 14 * k), int(50 - 14 * k), int(46 - 13 * k)))
    d.line([(X0 - 40, GROUND_Y), (X1 + 40, GROUND_Y)], fill=(176, 170, 160), width=4)
    d.text((X0 - 40, GROUND_Y + 14), "水平月面 Z = 0（物理碰撞面为平面，无起伏）",
           fill=(190, 186, 178), font=font(20))

    rng = np.random.default_rng(11)
    rocks = [
        (300, 1.80, 1.70, "大型岩石 1.80 m"),
        (620, 0.78, 0.95, "中型岩石 0.78 m"),
        (900, 0.33, 0.50, "小型岩石 0.33 m"),
        (1080, 0.15, 0.28, "碎石 0.15 m"),
    ]
    sh = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    sd = ImageDraw.Draw(sh)
    for cx, h_, w_, _ in rocks:
        L = h_ / math.tan(math.radians(13)) * PXM
        sd.ellipse([cx - w_ * PXM / 2 + L * 0.42, GROUND_Y - 10,
                    cx + w_ * PXM / 2 + L, GROUND_Y + 12], fill=(8, 8, 9, 200))
    img = Image.alpha_composite(img.convert("RGBA"),
                                sh.filter(ImageFilter.GaussianBlur(9))).convert("RGB")
    d = ImageDraw.Draw(img)

    for cx, h_, w_, _ in rocks:
        pts = rough_rock(rng, cx, GROUND_Y, h_, w_)
        d.polygon(pts, fill=(158, 152, 143), outline=(78, 74, 68))
        d.line(pts[: len(pts) // 3], fill=(232, 227, 216), width=3)

    # ------------------------------------------------------------ scan planes
    for x in range(X0, 1340, 30):
        d.line([(x, y_of(1.125)), (x + 15, y_of(1.125))], fill=CYAN, width=4)
        d.line([(x, y_of(0.390)), (x + 15, y_of(0.390))], fill=GREEN, width=4)
    d.line([(1300, y_of(1.125)), (1340, y_of(1.125))], fill=CYAN, width=4)

    # ------------------------------------------------------------ rover (side)
    # the rover is drawn facing LEFT (-X on screen) so the forward-looking
    # front-down LiDAR beam stays inside the figure
    front_x = 1150                    # model x = +0.90 (front bumper) maps here

    def mx(x_model):
        return front_x + (0.86 - x_model) * PXM

    d.rounded_rectangle([mx(0.90), y_of(0.72), mx(-0.82), y_of(0.20)], radius=12,
                        fill=(104, 112, 124), outline=(206, 212, 222), width=3)
    d.rounded_rectangle([mx(0.88), y_of(1.04), mx(0.44), y_of(0.70)], radius=10,
                        fill=(122, 130, 142), outline=(214, 220, 230), width=3)
    # cargo cylinder (radius 0.34, length 1.08) at model x = -0.25
    cx0, cx1 = mx(0.29), mx(-0.79)
    d.rounded_rectangle([cx0, y_of(1.12), cx1, y_of(0.44)], radius=16,
                        fill=(150, 160, 172), outline=(224, 230, 240), width=3)
    d.line([(cx0 + 6, y_of(0.78)), (cx1 - 6, y_of(0.78))], fill=(196, 204, 214), width=2)
    for lx in (mx(0.17), mx(-0.67)):
        d.line([(lx, y_of(0.44)), (lx, GROUND_Y - 0.30 * PXM)], fill=(190, 178, 120), width=6)
        d.line([(lx - 18, GROUND_Y - 0.30 * PXM), (lx + 18, GROUND_Y - 0.30 * PXM)],
               fill=(190, 178, 120), width=7)
    for wx in (0.65, -0.10, -0.65):
        cx = mx(wx)
        r = 0.22 * PXM
        d.ellipse([cx - r, y_of(0.22) - r, cx + r, y_of(0.22) + r],
                  fill=(52, 56, 64), outline=(176, 182, 192), width=3)
        d.line([(cx - r * 0.55, y_of(0.22)), (cx + r * 0.55, y_of(0.22))],
               fill=(150, 156, 166), width=2)

    # roof lidar marker
    mx_roof = mx(0.68)
    d.rectangle([mx_roof - 9, y_of(1.125) - 12, mx_roof + 9, y_of(1.125)], fill=CYAN)
    # rear lidar marker (points away from the scene, to the right)
    mx_rear = mx(-0.82)
    d.rectangle([mx_rear - 9, y_of(0.39) - 12, mx_rear + 9, y_of(0.39)], fill=GREEN)
    # front-down lidar + 30 deg beam, hitting the ground 1.85 m ahead (to the left)
    mx_fd = mx(0.78)
    d.rectangle([mx_fd - 7, y_of(1.07) - 10, mx_fd + 7, y_of(1.07)], fill=AMBER)
    hit_x = mx_fd - (1.07 / math.tan(math.radians(30))) * PXM
    for spread in (-1, 0, 1):
        d.line([(mx_fd, y_of(1.07)), (hit_x + spread * 30, GROUND_Y)], fill=AMBER, width=3)
    d.polygon([(hit_x, GROUND_Y - 4), (hit_x - 13, GROUND_Y - 20),
               (hit_x + 13, GROUND_Y - 20)], fill=AMBER)
    d.text((hit_x - 70, GROUND_Y + 22), "前下视落点（前向 ≈1.85 m）", fill=AMBER,
           font=font(17))

    # ------------------------------------------------------------- annotations
    # legend box (top right, above the rover)
    lx, ly = 980, 118
    d.rounded_rectangle([lx, ly, lx + 760, ly + 196], radius=12,
                        fill=(22, 24, 28), outline=(72, 76, 84), width=2)
    d.text((lx + 20, ly + 10), "扫描面（models/rover.xml）", fill=(226, 228, 234),
           font=font(20, True))
    legend = [((CYAN), "车顶导航 2D LiDAR  Z = 1.125 m（水平 360°）"),
              ((GREEN), "车尾 2D LiDAR  Z = 0.390 m"),
              ((AMBER), "前下视 LiDAR  Z = 1.070 m，下俯 30°")]
    for i, (col, text) in enumerate(legend):
        y = ly + 52 + i * 44
        for x in range(lx + 20, lx + 96, 18):
            d.line([(x, y + 8), (x + 11, y + 8)], fill=col, width=4)
        d.text((lx + 112, y - 4), text, fill=col, font=font(18))

    # rock labels: height + detection marker
    for cx, h_, _, label in rocks:
        top = GROUND_Y - h_ * PXM
        if h_ >= 1.125:
            col, mark = CYAN, "● 车顶+车尾"
        elif h_ >= 0.390:
            col, mark = GREEN, "● 车尾"
        else:
            col, mark = RED, "× 漏检"
        d.line([(cx, top - 4), (cx, top - 40)], fill=(140, 142, 148), width=2)
        f1, f2 = font(17), font(17, True)
        w1 = d.textlength(label, font=f1)
        d.rounded_rectangle([cx - 62, top - 78, cx - 62 + max(w1, 118) + 14, top - 26],
                            radius=6, fill=(18, 20, 24))
        d.text((cx - 55, top - 72), label, fill=(216, 218, 224), font=f1)
        d.text((cx - 55, top - 50), mark, fill=col, font=f2)

    # ------------------------------------------------------------------ title
    d.text((X0 - 40, 32), "岩石高度与三个 LiDAR 扫描面（按 models/rover.xml 配置）",
           fill=INK, font=font(37, True))
    d.text((X0 - 40, 84),
           "大型岩石需 ≥ 1.38 m 才能与 1.125 m 车顶平面稳定相交（含 0.25 m 余量）；"
           "中型岩石 0.50–0.90 m 可与 0.390 m 车尾平面相交。",
           fill=DIM, font=font(19))

    # ------------------------------------------------------------------ table
    sy = GROUND_Y + 66
    d.rounded_rectangle([X0 - 40, sy, X1 + 40, sy + 214], radius=14,
                        fill=(24, 26, 30), outline=(72, 76, 84), width=2)
    cols = [X0 - 8, X0 + 200, X0 + 440, X0 + 660, X0 + 880, X0 + 1120]
    header = ["高度分级", "场景取值", "车顶 1.125 m", "车尾 0.390 m", "前下 1.07 m/30°", "定位用途"]
    rows = [
        ("大型岩石", "1.30 – 2.00 m", "稳定相交 √", "稳定相交 √", "前向可见 √", "主定位特征（导航 LiDAR）"),
        ("中型岩石", "0.50 – 0.90 m", "不相交 ×", "稳定相交 √", "前向可见 √", "低平面辅助特征"),
        ("小型岩石", "0.12 – 0.24 m", "不相交 ×", "不相交 ×", "部分可见 △", "纯视觉装饰"),
        ("碎石群", "0.02 – 0.10 m", "不相交 ×", "不相交 ×", "地面细节 △", "地面纹理细节"),
    ]
    yy = sy + 14
    for i, row in enumerate([header] + rows):
        f = font(17, i == 0)
        col = (232, 232, 236) if i == 0 else (198, 200, 206)
        for cx, cell in zip(cols, row):
            d.text((cx, yy), cell, fill=col, font=f)
        yy += 30 if i == 0 else 42

    img.save(OUT)
    print("saved", OUT, img.size)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
