"""Convert the scene textures to PNG at MuJoCo-friendly sizes.

Why: the MuJoCo 3.17 wheel used for validation only accepts PNG textures
(JPEG loading fails with "unsupported content type"), and PNG also avoids
re-encoding drift.  The source JPGs stay untouched for documentation/preview.

Outputs
-------
* ``environments/assets/textures/png/lunar_ground_02_1024.png`` (ground, 1024 px)
* ``environments/assets/meshes/textures/png/rock_XX_512.png``    (7 rock maps, 512 px)

Usage:
    python tools/prepare_mujoco_textures.py
"""
from __future__ import annotations

import os

from PIL import Image

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ENV = os.path.join(ROOT, "environments")
TEX = os.path.join(ENV, "assets", "textures")
MESH_TEX = os.path.join(ENV, "assets", "meshes", "textures")

GROUND_SRC = os.path.join(TEX, "lunar_ground_02_diff_2k.jpg")
GROUND_OUT = os.path.join(TEX, "png", "lunar_ground_02_1024.png")


def save_png(src: str, dst: str, size: int) -> None:
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    with Image.open(src) as im:
        im = im.convert("RGB")
        if im.width != size:
            im = im.resize((size, size), Image.LANCZOS)
        im.save(dst, "PNG", optimize=True)


def main() -> int:
    save_png(GROUND_SRC, GROUND_OUT, 1024)
    print(f"{os.path.relpath(GROUND_OUT, ROOT)}  {os.path.getsize(GROUND_OUT)/1e6:.2f} MB")
    for i in range(1, 8):
        src = os.path.join(MESH_TEX, f"rock_{i:02d}_diff.jpg")
        dst = os.path.join(MESH_TEX, "png", f"rock_{i:02d}_diff_512.png")
        save_png(src, dst, 512)
        print(f"{os.path.relpath(dst, ROOT)}  {os.path.getsize(dst)/1e3:.0f} KB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
