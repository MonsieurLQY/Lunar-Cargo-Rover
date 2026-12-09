"""Prepare the composite lunar ground and rock PNG textures for MuJoCo.

Why: the MuJoCo 3.17 wheel used for validation only accepts PNG textures
(JPEG loading fails with "unsupported content type"), and PNG also avoids
re-encoding drift.  The source JPGs stay untouched for documentation/preview.

Outputs
-------
* ``environments/assets/textures/png/lunar_ground_02_1024.png`` (ground, 1024 px)
* ``environments/assets/meshes/textures/png/rock_XX_512.png``    (7 rock maps, 512 px)

Usage:
    python tools/prepare_mujoco_textures.py [--ground-only]
"""
from __future__ import annotations

import argparse
import os

import numpy as np
from PIL import Image, ImageFilter

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ENV = os.path.join(ROOT, "environments")
TEX = os.path.join(ENV, "assets", "textures")
MESH_TEX = os.path.join(ENV, "assets", "meshes", "textures")

GROUND_SRC = os.path.join(TEX, "lunar_ground_02_diff_2k.jpg")
GRAVEL_SRC = os.path.join(TEX, "lunar_gravel_01_diff_1k.jpg")
GROUND_OUT = os.path.join(TEX, "png", "lunar_ground_02_1024.png")


def save_png(src: str, dst: str, size: int) -> None:
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    with Image.open(src) as im:
        im = im.convert("RGB")
        if im.width != size:
            im = im.resize((size, size), Image.LANCZOS)
        im.save(dst, "PNG", optimize=True)


def wrap_edges(pixels: np.ndarray, width: int = 72) -> np.ndarray:
    """Blend opposite edges so the same texture can tile across the plane."""
    weight = 0.25 * (1.0 + np.cos(np.linspace(0.0, np.pi, width)))
    wrapped = pixels.copy()
    for axis in (0, 1):
        along = np.moveaxis(wrapped, axis, 0)
        first = along[:width].copy()
        last = along[-width:][::-1].copy()
        blend = weight[:, None]
        along[:width] = first + blend * (last - first)
        along[-width:][::-1] = last + blend * (first - last)
    return wrapped


def periodic_noise(rng: np.random.Generator, size: int, cells: int) -> np.ndarray:
    noise = rng.random((cells, cells)).astype(np.float32)
    padded = Image.fromarray(np.pad(noise, 2, mode="wrap"))
    scale = size // cells
    upscaled = padded.resize(((cells + 4) * scale,) * 2, Image.Resampling.BICUBIC)
    margin = 2 * scale
    return np.asarray(upscaled, dtype=np.float32)[margin:margin + size, margin:margin + size] - 0.5


def save_regolith() -> None:
    size = 1024
    rng = np.random.default_rng(42)
    with Image.open(GROUND_SRC) as image:
        dust = np.asarray(image.convert("L").resize((size, size), Image.Resampling.LANCZOS),
                          dtype=np.float32)
    with Image.open(GRAVEL_SRC) as image:
        gravel = image.convert("L").resize((size, size), Image.Resampling.LANCZOS)
        gravel_gray = np.asarray(gravel, dtype=np.float32)
        gravel_blur = np.asarray(gravel.filter(ImageFilter.GaussianBlur(radius=10)), dtype=np.float32)

    broad = periodic_noise(rng, size, cells=8)
    fine_mottle = periodic_noise(rng, size, cells=32)
    gravel_detail = wrap_edges(np.clip(gravel_gray - gravel_blur, -70.0, 70.0))
    # Soft patches vary the gravel density. Fine grain remains visible between them.
    patches = np.clip((broad + 0.40 * fine_mottle + 0.02) * 2.4, 0.0, 1.0)
    dust_detail = wrap_edges(dust - dust.mean())
    tone = (116.0 + 1.5 * dust_detail + 25.0 * broad + 8.0 * fine_mottle
            + (0.16 + 0.63 * patches) * gravel_detail)
    rgb = tone[..., None] + np.array([3.0, 0.0, -4.0])
    os.makedirs(os.path.dirname(GROUND_OUT), exist_ok=True)
    Image.fromarray(np.clip(rgb, 0, 255).astype(np.uint8)).save(GROUND_OUT, "PNG", optimize=True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ground-only", action="store_true", help="Regenerate just the ground texture")
    args = parser.parse_args()
    save_regolith()
    print(f"{os.path.relpath(GROUND_OUT, ROOT)}  {os.path.getsize(GROUND_OUT)/1e6:.2f} MB")
    if args.ground_only:
        return 0
    for i in range(1, 8):
        src = os.path.join(MESH_TEX, f"rock_{i:02d}_diff.jpg")
        dst = os.path.join(MESH_TEX, "png", f"rock_{i:02d}_diff_512.png")
        save_png(src, dst, 512)
        print(f"{os.path.relpath(dst, ROOT)}  {os.path.getsize(dst)/1e3:.0f} KB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
