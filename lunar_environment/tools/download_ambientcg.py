"""Download two grey gravel/pebble materials from ambientCG as a supplement for
"regolith with fine gravel" ground variety (task 4.2 of the assignment).

Only the 1K colour map is kept (file-size control); the zip is deleted.

Usage: python tools/download_ambientcg.py
"""
from __future__ import annotations

import json
import os
import urllib.request
import zipfile

from PIL import Image

UA = {
    "User-Agent": (
        "Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 "
        "(KHTML, like Gecko) Chrome/126.0 Safari/537.36"
    )
}
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TEX_DIR = os.path.join(ROOT, "environments", "assets", "textures")
TMP = os.path.join(ROOT, "_ambientcg")
TARGETS = {"lunar_gravel_01": "Gravel043", "lunar_gravel_02": "Gravel026"}


def get(url: str, tries: int = 3) -> bytes:
    last = None
    for i in range(tries):
        try:
            with urllib.request.urlopen(urllib.request.Request(url, headers=UA), timeout=180) as r:
                return r.read()
        except Exception as exc:  # noqa: BLE001
            last = exc
    raise RuntimeError(f"{url}: {last}")


def main() -> int:
    os.makedirs(TMP, exist_ok=True)
    os.makedirs(TEX_DIR, exist_ok=True)
    out = {}
    for key, asset in TARGETS.items():
        meta = json.loads(get(f"https://ambientcg.com/api/v2/full_json?id={asset}"
                              f"&include=downloadData"))
        rec = next(a for a in meta["foundAssets"] if a["assetId"] == asset)
        zips = (rec["downloadFolders"]["default"]["downloadFiletypeCategories"]["zip"]["downloads"])
        pick = next(d for d in zips if "1K-JPG" in d["fileName"])
        zpath = os.path.join(TMP, pick["fileName"])
        if not os.path.exists(zpath):
            with open(zpath, "wb") as fh:
                fh.write(get(pick["downloadLink"]))
        with zipfile.ZipFile(zpath) as zf:
            name = next(n for n in zf.namelist() if "_Color" in n and n.lower().endswith(".jpg"))
            img = Image.open(zf.open(name)).convert("RGB")
        dst = os.path.join(TEX_DIR, f"{key}_diff_1k.jpg")
        img.save(dst, "JPEG", quality=90, optimize=True, progressive=True)
        out[key] = {
            "asset_id": asset,
            "title": rec["displayName"],
            "page_url": f"https://ambientcg.com/a/{asset}",
            "license": "CC0 1.0 (ambientCG)",
            "tile_cm": rec.get("dimensionX"),
            "file": os.path.relpath(dst, ROOT).replace("\\", "/"),
            "px": list(img.size),
            "bytes": os.path.getsize(dst),
            "download_url": pick["downloadLink"],
        }
        print(f"{key} <- {asset}: {img.size[0]}px, {os.path.getsize(dst)/1e6:.2f} MB")
    with open(os.path.join(TMP, "_ambientcg_report.json"), "w", encoding="utf-8") as fh:
        json.dump(out, fh, indent=2, ensure_ascii=False)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
