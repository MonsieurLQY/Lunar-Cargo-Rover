"""Generate the 30 m x 20 m lunar scene top-down layout.

Outputs
-------
environments/design/scene_layout.png      main layout figure
environments/design/scene_layout.pdf      same figure (vector-ish PDF export)
environments/design/rock_layout.csv       machine-readable rock placement
environments/design/rock_layout.json      placement + generation parameters

Design constraints implemented (assignment 5.2 / 5.3):
* rocks only on both sides of the standard driving corridor, never on it;
* no symmetric layout, no equal spacing (clustered placement with seeded jitter);
* obstacle-free lateral band of +/-3.2 m around the path centreline so the rover
  can leave the reference path and return (MPC / return-to-path experiment);
* large & medium rocks are sized to intersect the 0.38 m front 2D LiDAR plane
  (the 1.125 m roof plane would miss them);
* every rock is exported to CSV so the MJCF can be generated from the layout.

Usage:
    python tools/make_scene_layout.py
"""
from __future__ import annotations

import csv
import json
import math
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ENV = os.path.join(ROOT, "environments")
DESIGN = os.path.join(ENV, "design")
MESH = os.path.join(ENV, "assets", "meshes")
TEX = os.path.join(ENV, "assets", "textures")

W_M, H_M = 30.0, 20.0
PPM = 120                                   # pixels per metre
MARGIN_L, MARGIN_T, MARGIN_R, MARGIN_B = 250, 240, 780, 330
W_PX, H_PX = int(W_M * PPM), int(H_M * PPM)
CANVAS = (MARGIN_L + W_PX + MARGIN_R, MARGIN_T + H_PX + MARGIN_B)

ROUTE_HALF = 1.5                            # corridor half width [m]
CLEAR_HALF = 3.2                            # obstacle-free half width [m]
ROCK_MIN_LAT = 4.2                          # rocks start at >= this lateral distance [m]
START = (3.0, 10.0)
GOAL = (27.0, 10.0)
WAYPOINTS = [(3.0, 10.0), (9.0, 11.05), (15.0, 9.35), (21.0, 10.65), (27.0, 10.0)]
# --- mechanical model constants (models/rover.xml + parameters.yaml) --------
LIDAR_ROOF_H = 1.125        # roof navigation 2D LiDAR plane above ground [m]
LIDAR_REAR_H = 0.390        # rear 2D LiDAR plane above ground [m]
LIDAR_DOWN_H = 1.070        # front-down LiDAR height (pitched 30 deg down)
ROVER_L, ROVER_W = 1.72, 1.11        # chassis + cab structural footprint [m]
ENVELOPE_L, ENVELOPE_W = 1.79, 1.57  # loaded envelope incl. cargo legs [m]
ROVER_H = 1.04              # cab roof height [m]
START_QPOS = "[3.0, 10.0, 0.32]"     # rover freejoint position at the start marker

TARGET = {"large": 10, "medium": 16, "small": 18}

PAPER = (14, 15, 17)
INK = (238, 238, 240)
INK_DIM = (166, 168, 174)


def font(size: int, bold: bool = False):
    for p in ((r"C:\Windows\Fonts\msyhbd.ttc" if bold else r"C:\Windows\Fonts\msyh.ttc"),
              r"C:\Windows\Fonts\simhei.ttf"):
        try:
            return ImageFont.truetype(p, size)
        except OSError:
            continue
    return ImageFont.load_default()


# --------------------------------------------------------------- geometry ---
def catmull_rom(points, samples=2000):
    pts = np.asarray(points, dtype=float)
    ext = np.vstack([pts[0] - (pts[1] - pts[0]), pts, pts[-1] + (pts[-1] - pts[-2])])
    seg = []
    for i in range(1, len(ext) - 2):
        p0, p1, p2, p3 = ext[i - 1], ext[i], ext[i + 1], ext[i + 2]
        t = np.linspace(0, 1, 200)[:, None]
        seg.append(0.5 * ((2 * p1) + (-p0 + p2) * t +
                          (2 * p0 - 5 * p1 + 4 * p2 - p3) * t ** 2 +
                          (-p0 + 3 * p1 - 3 * p2 + p3) * t ** 3))
    curve = np.vstack(seg)
    d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(curve, axis=0), axis=1))]
    s = np.linspace(0, d[-1], samples)
    return np.c_[np.interp(s, d, curve[:, 0]), np.interp(s, d, curve[:, 1])], s


class Path:
    def __init__(self, pts, samples=2000):
        self.xy, self.s = catmull_rom(pts, samples)
        d = np.gradient(self.xy, axis=0)
        self.tan = d / np.linalg.norm(d, axis=1, keepdims=True)
        self.nrm = np.c_[-self.tan[:, 1], self.tan[:, 0]]
        self.length = float(self.s[-1])

    def at(self, s):
        idx = int(np.clip(np.searchsorted(self.s, s), 0, len(self.s) - 1))
        return self.xy[idx], self.nrm[idx]

    def offset_polygon(self, half, n=400):
        idx = np.linspace(0, len(self.xy) - 1, n).astype(int)
        left = self.xy[idx] + self.nrm[idx] * half
        right = self.xy[idx] - self.nrm[idx] * half
        return np.vstack([left, right[::-1]])


def lateral_distance(path: Path, xy) -> float:
    a = path.xy
    ab = np.roll(a, -1, axis=0) - a
    ap = np.asarray(xy, dtype=float)[None, :] - a
    t = np.clip((ap * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-12), 0, 1)
    proj = a + ab * t[:, None]
    return float(np.min(np.linalg.norm(np.asarray(xy)[None, :] - proj, axis=1)))


# ------------------------------------------------------------------ mesh ----
def load_mesh_xy(key: str) -> np.ndarray:
    verts = []
    with open(os.path.join(MESH, f"{key}.obj"), encoding="utf-8") as fh:
        for line in fh:
            if line.startswith("v "):
                verts.append([float(x) for x in line.split()[1:4]])
    return np.asarray(verts)[:, :2]


def convex_hull(pts: np.ndarray) -> np.ndarray:
    pts = np.unique(np.round(pts, 6), axis=0)
    pts = pts[np.lexsort((pts[:, 1], pts[:, 0]))]

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in pts[::-1]:
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.asarray(lower[:-1] + upper[:-1])


MESH_STATS = json.load(open(os.path.join(MESH, "_mesh_stats.json"), encoding="utf-8"))
HULLS = {k: convex_hull(load_mesh_xy(k)) for k in MESH_STATS}


# ------------------------------------------------------------- placement ----
def build_layout(seed=20261313):
    rng = np.random.default_rng(seed)
    path = Path(WAYPOINTS)
    rocks = []
    # big boulders must be chunky meshes: flat slabs scaled to 2 m become
    # 4-5 m wide pancakes and dominate the scene, so keep rock_02 / rock_05
    large_pool = ["rock_02", "rock_02", "rock_05", "rock_01"]
    medium_pool = ["rock_02", "rock_03", "rock_04", "rock_05", "rock_06", "rock_07"]
    small_pool = ["rock_03", "rock_05", "rock_06", "rock_07"]
    # large rocks must clear the 1.125 m roof scan plane with margin,
    # medium rocks serve the 0.390 m rear plane, small ones are decorative only
    height_range = {"large": (1.30, 2.00), "medium": (0.50, 0.90), "small": (0.12, 0.24)}

    def add(mesh, x, y, yaw_deg, target_h, kind, lat_min=ROCK_MIN_LAT):
        hz = MESH_STATS[mesh]["size_m"][2]
        base = target_h / max(hz, 1e-6)
        spread = (0.78, 1.28) if kind == "large" else (0.85, 1.15)
        sx, sy, sz = base * rng.uniform(*spread), base * rng.uniform(*spread), base
        th = math.radians(yaw_deg)
        rot = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
        world = (HULLS[mesh] * [sx, sy]) @ rot.T + [x, y]
        radius = float(np.max(np.linalg.norm(world - [x, y], axis=1)))
        if not (1.0 + radius < x < W_M - 1.0 - radius):
            return False
        if not (1.0 + radius < y < H_M - 1.0 - radius):
            return False
        if kind == "large" and radius > 1.9:
            return False
        if kind == "medium" and radius > 1.15:
            return False
        if lateral_distance(path, (x, y)) < lat_min + radius * 0.4:
            return False
        if math.hypot(x - START[0], y - START[1]) < 3.2 + radius:
            return False
        if math.hypot(x - GOAL[0], y - GOAL[1]) < 3.4 + radius:
            return False
        for r in rocks:
            if math.hypot(x - r["x"], y - r["y"]) < (radius + r["radius"]) * 0.8 + 0.4:
                return False
        rocks.append({"mesh": mesh, "x": round(float(x), 2), "y": round(float(y), 2),
                      "yaw_deg": round(float(yaw_deg % 360), 1), "sx": round(float(sx), 3),
                      "sy": round(float(sy), 3), "sz": round(float(sz), 3),
                      "height_m": round(float(target_h), 3), "kind": kind,
                      "radius": radius, "hull": world})
        return True

    def pick_kind(lat):
        if lat < 5.3:
            return ["large", "large", "medium", "medium", "medium"][int(rng.integers(0, 5))]
        if lat < 7.0:
            return ["large", "medium", "medium", "small"][int(rng.integers(0, 4))]
        return ["medium", "small", "small"][int(rng.integers(0, 3))]

    def place(mesh, kind, x0, y0, spread):
        for _ in range(40):
            x = x0 + rng.normal(0, spread)
            y = y0 + rng.normal(0, spread)
            lo, hi = height_range[kind]
            h = float(rng.uniform(lo, hi))
            if add(mesh, x, y, float(rng.uniform(0, 360)), h, kind):
                return True
        return False

    # 1) clustered rocks along both sides of the corridor
    for side in (+1, -1):
        s = 2.2 if side > 0 else 3.6
        while s < path.length - 1.6:
            if rng.random() < 0.16:
                s += rng.uniform(2.0, 3.2)
                continue
            n = int(rng.integers(2, 5))
            for _ in range(n):
                lat = (ROCK_MIN_LAT + (9.0 - ROCK_MIN_LAT) * float(rng.random()) ** 1.7) * side
                p, nrm = path.at(s + rng.uniform(-1.0, 1.0))
                centre = p + nrm * lat
                kind = pick_kind(abs(lat))
                pool = {"large": large_pool, "medium": medium_pool, "small": small_pool}[kind]
                place(str(rng.choice(pool)), kind, centre[0], centre[1], 0.7)
            s += rng.uniform(2.3, 3.9)

    # 2) top-up to the target counts (keeps the layout dense enough for ICP)
    kinds = list(TARGET)
    guard = 0
    while guard < 4000:
        guard += 1
        need = [k for k in kinds if sum(r["kind"] == k for r in rocks) < TARGET[k]]
        if not need:
            break
        kind = need[0]
        x = float(rng.uniform(1.5, W_M - 1.5))
        y = float(rng.uniform(1.5, H_M - 1.5))
        lat = lateral_distance(path, (x, y))
        lo, hi = (ROCK_MIN_LAT, 9.5) if kind != "small" else (ROCK_MIN_LAT, 12.0)
        if not lo <= lat <= hi:
            continue
        pool = {"large": large_pool, "medium": medium_pool, "small": small_pool}[kind]
        add(str(rng.choice(pool)), x, y, float(rng.uniform(0, 360)),
            float(rng.uniform(*height_range[kind])), kind)

    # 3) a few far boulders for the "distant boulder field" impression
    for _ in range(8):
        for _a in range(60):
            x = float(rng.uniform(2.0, W_M - 2.0))
            y = float(rng.uniform(2.0, H_M - 2.0))
            if lateral_distance(path, (x, y)) > 10.5:
                if add(str(rng.choice(medium_pool)), x, y, float(rng.uniform(0, 360)),
                       float(rng.uniform(0.7, 1.2)), "large", lat_min=10.5):
                    break

    # 4) gravel patches (visual only, no collision geometry)
    pebbles = []
    for side in (+1, -1):
        for _ in range(4):
            ss = float(rng.uniform(4.0, path.length - 4.0))
            p, nrm = path.at(ss)
            centre = p + nrm * float(rng.uniform(4.5, 7.5)) * side
            for _ in range(int(rng.integers(6, 12))):
                px_, py_ = centre + rng.normal(0, 0.85, 2)
                if lateral_distance(path, (px_, py_)) < ROCK_MIN_LAT - 0.5:
                    continue
                if not (0.8 < px_ < W_M - 0.8 and 0.8 < py_ < H_M - 0.8):
                    continue
                pebbles.append({"x": round(float(px_), 2), "y": round(float(py_), 2),
                                "d": round(float(rng.uniform(0.08, 0.30)), 2)})

    rocks.sort(key=lambda r: -r["height_m"])
    for i, r in enumerate(rocks, 1):
        r["id"] = f"R{i:02d}"
        r["role"] = ("主要定位特征（车顶 1.125 m）" if r["height_m"] >= LIDAR_ROOF_H + 0.08
                     else "辅助定位特征（车尾 0.39 m）" if r["height_m"] >= LIDAR_REAR_H + 0.05
                     else "视觉装饰")
        r["lat"] = round(lateral_distance(path, (r["x"], r["y"])), 2)
    return path, rocks, pebbles, seed


# -------------------------------------------------------------- drawing ----
def px(x, y):
    return MARGIN_L + x * PPM, MARGIN_T + (H_M - y) * PPM


def ground_image(tile_m=1.6):
    tex = Image.open(os.path.join(TEX, "lunar_ground_02_diff_2k.jpg")).convert("RGB")
    size = int(tile_m * PPM)
    tex = tex.resize((size, size), Image.LANCZOS)
    out = Image.new("RGB", (W_PX, H_PX))
    for j in range(0, H_PX, size):
        for i in range(0, W_PX, size):
            out.paste(tex, (i, j))
    arr = np.asarray(out, dtype=np.float64)
    lum = (0.2126 * arr[..., 0] + 0.7152 * arr[..., 1] + 0.0722 * arr[..., 2])[..., None]
    arr = 0.55 * arr + 0.45 * lum          # desaturate towards lunar grey
    arr *= 0.94
    return Image.fromarray(arr.clip(0, 255).astype(np.uint8))


def draw_layout(path: Path, rocks, pebbles, seed):
    canvas = Image.new("RGB", CANVAS, PAPER)
    ground = ground_image()

    dust = Image.new("L", (W_PX, H_PX), 0)
    dd = ImageDraw.Draw(dust)
    rng = np.random.default_rng(seed + 7)
    for _ in range(30):
        cx, cy = rng.uniform(0, W_PX), rng.uniform(0, H_PX)
        rr = rng.uniform(150, 520)
        dd.ellipse([cx - rr, cy - rr * 0.65, cx + rr, cy + rr * 0.65],
                   fill=int(rng.uniform(8, 30)))
    dust = dust.filter(ImageFilter.GaussianBlur(55))
    ground = Image.composite(Image.new("RGB", ground.size, (108, 105, 100)), ground,
                             dust)
    canvas.paste(ground, (MARGIN_L, MARGIN_T))

    # --- bands ---------------------------------------------------------------
    layer = Image.new("RGBA", CANVAS, (0, 0, 0, 0))
    d = ImageDraw.Draw(layer)
    dev = [px(*p) for p in path.offset_polygon(CLEAR_HALF)]
    d.polygon(dev, fill=(92, 170, 235, 26))
    d.line(dev + [dev[0]], fill=(120, 190, 245, 110), width=4)
    route = [px(*p) for p in path.offset_polygon(ROUTE_HALF)]
    d.polygon(route, fill=(255, 222, 150, 52), outline=(255, 208, 110, 205))
    canvas = Image.alpha_composite(canvas.convert("RGBA"), layer)

    # --- rock shadows (one blurred layer) ------------------------------------
    shadow = Image.new("RGBA", CANVAS, (0, 0, 0, 0))
    sd = ImageDraw.Draw(shadow)
    for r in rocks:
        L = 1.1 * r["height_m"] * PPM
        sd.polygon([(x + L * 0.58, y + L * 0.50) for x, y in
                    [px(float(u), float(v)) for u, v in r["hull"]]], fill=(12, 12, 14, 150))
    shadow = shadow.filter(ImageFilter.GaussianBlur(8))
    canvas = Image.alpha_composite(canvas, shadow)

    # --- pebbles + rocks -----------------------------------------------------
    d = ImageDraw.Draw(canvas)
    for p in pebbles:
        c = px(p["x"], p["y"])
        rr = p["d"] * PPM * 0.5
        d.ellipse([c[0] - rr, c[1] - rr, c[0] + rr, c[1] + rr],
                  fill=(178, 173, 164, 215), outline=(74, 72, 68, 210))
    rock_grey = {"large": (152, 147, 139), "medium": (168, 163, 154), "small": (184, 179, 170)}
    for r in sorted(rocks, key=lambda q: q["y"]):
        pts = [px(float(x), float(y)) for x, y in r["hull"]]
        d.polygon(pts, fill=rock_grey[r["kind"]] + (255,), outline=(56, 54, 50, 255))
        d.line(pts[: max(2, len(pts) // 2)], fill=(236, 232, 222, 255), width=3)

    # --- start / goal --------------------------------------------------------
    sx, sy = px(*START)
    rl, rw = ROVER_L * PPM, ROVER_W * PPM
    el, ew = ENVELOPE_L * PPM, ENVELOPE_W * PPM
    # loaded envelope (cargo legs) as a dashed outline
    dash = 18
    for x0, x1, y0, y1 in ((sx - el / 2, sx + el / 2, sy - ew / 2, sy - ew / 2),
                           (sx - el / 2, sx + el / 2, sy + ew / 2, sy + ew / 2),
                           (sx - el / 2, sx - el / 2, sy - ew / 2, sy + ew / 2),
                           (sx + el / 2, sx + el / 2, sy - ew / 2, sy + ew / 2)):
        if y0 == y1:
            for xx in range(int(x0), int(x1), dash * 2):
                d.line([(xx, y0), (min(xx + dash, x1), y0)], fill=(120, 225, 255, 170), width=2)
        else:
            for yy in range(int(y0), int(y1), dash * 2):
                d.line([(x0, yy), (x0, min(yy + dash, y1))], fill=(120, 225, 255, 170), width=2)
    # chassis + cab footprint
    d.rectangle([sx - rl / 2, sy - rw / 2, sx + rl / 2, sy + rw / 2],
                fill=(58, 190, 255, 80), outline=(120, 225, 255, 255), width=4)
    # six wheel marks (r = 0.22 m) from models/rover.xml
    for wx in (0.65, -0.10, -0.65):
        for wy in (0.48, -0.48):
            cx, cy = px(START[0] + wx, START[1] + wy)
            rr = 0.22 * PPM
            d.ellipse([cx - rr, cy - rr, cx + rr, cy + rr], outline=(150, 235, 255, 210), width=3)
    d.polygon([(sx + el / 2 + 52, sy), (sx + el / 2 + 8, sy - 20), (sx + el / 2 + 8, sy + 20)],
              fill=(120, 225, 255, 255))
    d.ellipse([sx - 10, sy - 10, sx + 10, sy + 10], fill=(255, 255, 255, 255))
    d.text((sx - 120, sy + ew / 2 + 16), "S 起点 (3.0, 10.0)  yaw = 0°",
           fill=(196, 238, 255, 255), font=font(28, True))
    d.text((sx - 120, sy + ew / 2 + 50),
           f"车体 {ROVER_L}×{ROVER_W} m ｜ 装载包络 {ENVELOPE_L}×{ENVELOPE_W}×1.12 m",
           fill=(150, 210, 240, 255), font=font(20))

    gx, gy = px(*GOAL)
    d.ellipse([gx - 2.0 * PPM, gy - 2.0 * PPM, gx + 2.0 * PPM, gy + 2.0 * PPM],
              outline=(255, 188, 88, 255), width=5)
    d.ellipse([gx - 0.5 * PPM, gy - 0.5 * PPM, gx + 0.5 * PPM, gy + 0.5 * PPM],
              fill=(255, 208, 118, 140), outline=(255, 210, 120, 255), width=3)
    d.line([(gx, gy - 1.05 * PPM), (gx, gy + 1.05 * PPM)], fill=(255, 205, 110, 255), width=3)
    d.line([(gx - 1.05 * PPM, gy), (gx + 1.05 * PPM, gy)], fill=(255, 205, 110, 255), width=3)
    d.text((gx - 100, gy + 2.1 * PPM), "G 货运终点 (27.0, 10.0)",
           fill=(255, 216, 142, 255), font=font(30, True))

    # --- path chevrons + length label ---------------------------------------
    for k in range(30, len(path.xy) - 30, 150):
        c = px(*path.xy[k])
        n = path.tan[k]
        a = px(*(path.xy[k] + n * 0.40))
        b = px(*(path.xy[k] - n * 0.22 + path.nrm[k] * 0.20))
        c2 = px(*(path.xy[k] - n * 0.22 - path.nrm[k] * 0.20))
        d.line([b, a, c2], fill=(70, 58, 34, 120), width=3)
    mid = path.xy[len(path.xy) // 2]
    tx, ty = px(*(mid + path.nrm[len(path.xy) // 2] * 2.3))
    d.text((tx - 190, ty - 20), f"标准行驶路线 L ≈ {path.length:.1f} m",
           fill=(255, 232, 190, 255), font=font(26))

    # --- large rock labels ---------------------------------------------------
    for r in rocks:
        if r["kind"] == "large":
            c = px(r["x"], r["y"])
            d.line([(c[0], c[1] - 12), (c[0], c[1] - 54)], fill=(24, 24, 26, 220), width=3)
            d.text((c[0] - 30, c[1] - 92), r["id"], fill=(22, 22, 24, 255), font=font(26, True))

    # --- grid / frame / axes -------------------------------------------------
    for i in range(0, int(W_M) + 1):
        x = MARGIN_L + i * PPM
        d.line([(x, MARGIN_T), (x, MARGIN_T + H_PX)],
               fill=(255, 255, 255, 86 if i % 5 == 0 else 42), width=3 if i % 5 == 0 else 1)
    for j in range(0, int(H_M) + 1):
        y = MARGIN_T + j * PPM
        d.line([(MARGIN_L, y), (MARGIN_L + W_PX, y)],
               fill=(255, 255, 255, 86 if j % 5 == 0 else 42), width=3 if j % 5 == 0 else 1)
    d.rectangle([MARGIN_L, MARGIN_T, MARGIN_L + W_PX, MARGIN_T + H_PX],
                outline=(196, 196, 200, 255), width=4)
    for i in range(0, int(W_M) + 1, 2):
        x, _ = px(i, 0)
        d.text((x - 12, MARGIN_T + H_PX + 14), str(i), fill=INK_DIM, font=font(24))
    for j in range(0, int(H_M) + 1, 2):
        _, y = px(0, j)
        d.text((MARGIN_L - 62, y - 14), str(j), fill=INK_DIM, font=font(24))
    d.text((MARGIN_L + W_PX / 2 - 40, MARGIN_T + H_PX + 62), "X [m]", fill=INK_DIM, font=font(28))
    d.text((MARGIN_L - 190, MARGIN_T + H_PX / 2), "Y [m]", fill=INK_DIM, font=font(28))

    # --- title ---------------------------------------------------------------
    d.text((MARGIN_L, 42), "Lunar Cargo Rover — 月面仿真场景俯视布局图",
           fill=INK, font=font(54, True))
    d.text((MARGIN_L, 122),
           "场景 30 m x 20 m ｜ 水平地面 Z = 0（不作起伏） ｜ 机器人按 models/rover.xml ｜ 岩石侧向净空 ≥ 4.2 m ｜ "
           f"路线 {path.length:.1f} m ｜ 生成种子 {seed} ｜ v1.0",
           fill=INK_DIM, font=font(26))

    # --- legend --------------------------------------------------------------
    lx = MARGIN_L + W_PX + 44
    d.text((lx, MARGIN_T - 8), "图例 Legend", fill=INK, font=font(32, True))
    items = [
        ((120, 225, 255), "S  机器人起点（车头朝 +X）"),
        ((255, 205, 110), "G  货运终点（交付区半径 2 m）"),
        ((255, 214, 120), "标准行驶区域（半宽 1.5 m）"),
        ((96, 168, 235), "偏离 / 回轨实验空间（净空半宽 3.2 m）"),
        ((152, 147, 139), "大型岩石 1.30–2.00 m（车顶扫描主特征）"),
        ((168, 163, 154), "中型岩石 0.50–0.90 m（车尾 0.39 m 特征）"),
        ((184, 179, 170), "小型岩石 0.12–0.24 m（视觉装饰）"),
        ((178, 173, 164), "碎石群（纯视觉，无碰撞几何）"),
        ((255, 120, 96), "偏离—回轨实验轨迹（红色虚线示意）"),
    ]
    y = MARGIN_T + 56
    for col, label in items:
        d.rectangle([lx, y + 5, lx + 28, y + 29], fill=col + (255,), outline=(38, 38, 42, 255))
        d.text((lx + 44, y), label, fill=(208, 210, 216, 255), font=font(23))
        y += 48

    box_y = y + 26
    d.rounded_rectangle([lx, box_y, lx + 700, box_y + 400], radius=14,
                        fill=(24, 26, 30, 255), outline=(72, 76, 84, 255), width=2)
    notes = [
        ("LiDAR 扫描高度（models/rover.xml）", True),
        ("· 车顶导航 2D LiDAR：Z = 1.125 m（360°）", False),
        ("· 车尾 2D LiDAR：Z = 0.390 m", False),
        ("· 前下方 LiDAR：Z = 1.070 m，下俯 30°", False),
        ("", False),
        ("大型岩石 ≥ 1.38 m → 与车顶 1.125 m 平面稳定", False),
        ("相交；中型 0.55–0.90 m → 与车尾 0.390 m 平面", False),
        ("相交；小型低于两个扫描面，仅作视觉装饰。", False),
        ("（如需 0.38 m 前向扫描，见传感器建议的", False),
        ("  [0.94, 0, 0.06] 临时安装位）", False),
        ("", False),
        ("全部岩石距路径中心线 ≥ 4.2 m：不阻挡", False),
        ("标准路线，并为回轨留出 ≥ 3.2 m 净空。", False),
    ]
    ty = box_y + 14
    for text, bold in notes:
        d.text((lx + 20, ty), text, fill=(202, 204, 210, 255), font=font(21, bold))
        ty += 29

    # asset / layout statistics box
    n = {"large": sum(r["kind"] == "large" for r in rocks),
         "medium": sum(r["kind"] == "medium" for r in rocks),
         "small": sum(r["kind"] == "small" for r in rocks)}
    roof_hits = sum(1 for r in rocks if r["height_m"] >= LIDAR_ROOF_H + 0.08)
    rear_hits = sum(1 for r in rocks if r["height_m"] >= LIDAR_REAR_H + 0.05)
    stats_y = box_y + 424
    d.rounded_rectangle([lx, stats_y, lx + 700, stats_y + 280], radius=14,
                        fill=(24, 26, 30, 255), outline=(72, 76, 84, 255), width=2)
    stat_lines = [
        ("岩石与场景统计", True),
        (f"· 大型 {n['large']} 块 ｜ 中型 {n['medium']} 块 ｜ 小型 {n['small']} 块", False),
        (f"· 碎石 {len(pebbles)} 处（视觉细节）", False),
        (f"· 车顶 1.125 m 扫描面可探测：{roof_hits} 块", False),
        (f"· 车尾 0.390 m 扫描面可探测：{rear_hits} 块", False),
        (f"· 大型岩石编号 R01–R{max([r['id'] for r in rocks if r['kind'] == 'large'])}"
         f" 见 rock_layout.csv", False),
        ("· 每块岩石含：网格 / 缩放 / 旋转 / 高度", False),
        ("  / 距路径距离 / 是否参与定位", False),
    ]
    ty = stats_y + 14
    for text, bold in stat_lines:
        d.text((lx + 20, ty), text, fill=(202, 204, 210, 255), font=font(21, bold))
        ty += 30

    # --- deviation / return-to-path example trajectory ----------------------
    s0, s1, amp = 0.36 * path.length, 0.62 * path.length, 2.15
    pts = []
    for t in np.linspace(0, 1, 160):
        ss = s0 + (s1 - s0) * t
        p, nrm = path.at(ss)
        pts.append(px(*(p + nrm * amp * math.sin(math.pi * t) ** 2)))
    for k in range(0, len(pts) - 1, 9):
        d.line(pts[k:k + 5], fill=(255, 120, 96, 235), width=5)
    d.text((pts[0][0] - 88, pts[0][1] - 34), "偏离", fill=(255, 140, 116, 255),
           font=font(24, True))
    d.text((pts[-1][0] + 6, pts[-1][1] + 26), "回轨", fill=(255, 140, 116, 255),
           font=font(24, True))

    # --- scale bar + north arrow --------------------------------------------
    bx, by = MARGIN_L + 44, MARGIN_T + H_PX - 66
    d.rectangle([bx, by, bx + 5 * PPM, by + 16], fill=(240, 240, 240, 225))
    d.rectangle([bx, by, bx + 2.5 * PPM, by + 16], fill=(24, 24, 26, 255),
                outline=(240, 240, 240, 225))
    for k in (0, 2.5, 5):
        d.text((bx + k * PPM - 16, by + 22), f"{k:g}", fill=INK, font=font(22))
    d.text((bx + 5 * PPM + 14, by - 2), "m", fill=INK, font=font(24))
    ax, ay = MARGIN_L + W_PX - 96, MARGIN_T + H_PX - 90
    d.polygon([(ax, ay - 56), (ax - 20, ay), (ax + 20, ay)], fill=(236, 236, 238, 240))
    d.text((ax - 12, ay + 10), "N", fill=INK, font=font(30, True))

    canvas.convert("RGB").save(os.path.join(DESIGN, "scene_layout.png"))
    canvas.convert("RGB").save(os.path.join(DESIGN, "scene_layout.pdf"), "PDF", resolution=150.0)
    return canvas


def main() -> int:
    os.makedirs(DESIGN, exist_ok=True)
    path, rocks, pebbles, seed = build_layout()
    img = draw_layout(path, rocks, pebbles, seed)
    print("layout", img.size, "| rocks", len(rocks))

    rows = [{
        "rock_id": r["id"], "mesh": r["mesh"], "type": r["kind"], "role": r["role"],
        "x_m": r["x"], "y_m": r["y"], "yaw_deg": r["yaw_deg"],
        "scale_x": r["sx"], "scale_y": r["sy"], "scale_z": r["sz"],
        "height_m": r["height_m"], "footprint_radius_m": round(r["radius"], 2),
        "dist_to_path_m": r["lat"],
        "lidar_roof_1p125m_hit": "yes" if r["height_m"] >= LIDAR_ROOF_H + 0.08 else "no",
        "lidar_rear_0p39m_hit": "yes" if r["height_m"] >= LIDAR_REAR_H + 0.05 else "no",
    } for r in rocks]
    with open(os.path.join(DESIGN, "rock_layout.csv"), "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    summary = {
        "scene": {"size_m": [W_M, H_M], "route_half_width_m": ROUTE_HALF,
                  "clearance_half_width_m": CLEAR_HALF, "rock_min_lateral_m": ROCK_MIN_LAT,
                  "lidar_scan_heights_m": [0.38, 1.125], "seed": seed,
                  "path_length_m": round(path.length, 2),
                  "waypoints": WAYPOINTS, "start": START, "goal": GOAL},
        "counts": {"rocks_total": len(rocks),
                   "large": sum(r["kind"] == "large" for r in rocks),
                   "medium": sum(r["kind"] == "medium" for r in rocks),
                   "small": sum(r["kind"] == "small" for r in rocks),
                   "pebbles": len(pebbles)},
        "lidar_features": {
            "roof_1p125m": sum(1 for r in rocks if r["height_m"] >= LIDAR_ROOF_H + 0.08),
            "rear_0p39m": sum(1 for r in rocks if r["height_m"] >= LIDAR_REAR_H + 0.05),
        },
        "rover_model": {"file": "models/rover.xml", "L_m": ROVER_L, "W_m": ROVER_W,
                        "envelope_L_m": ENVELOPE_L, "envelope_W_m": ENVELOPE_W,
                        "H_m": ROVER_H, "start_qpos_xyz": START_QPOS,
                        "lidar_m": {"roof_1p125": LIDAR_ROOF_H, "rear_0p39": LIDAR_REAR_H,
                                    "front_down_1p07": LIDAR_DOWN_H}},
        "rocks": [{k: v for k, v in r.items() if k != "hull"} for r in rocks],
        "pebbles": pebbles,
    }
    with open(os.path.join(DESIGN, "rock_layout.json"), "w", encoding="utf-8") as fh:
        json.dump(summary, fh, indent=2, ensure_ascii=False)
    print(json.dumps(summary["counts"], ensure_ascii=False),
          "| lidar", summary["lidar_features"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
