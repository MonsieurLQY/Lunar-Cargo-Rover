"""Download selected CC0 assets from Poly Haven (polyhaven.com).

Only low-resolution variants are downloaded on purpose (task 6.3: file size control).
Outputs a manifest JSON that later scripts use to build asset_catalog.csv.

Usage:
    python tools/download_polyhaven.py [--res 1k]
"""
from __future__ import annotations

import hashlib
import json
import os
import sys
import time
import urllib.request

UA = {
    "User-Agent": (
        "Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 "
        "(KHTML, like Gecko) Chrome/126.0 Safari/537.36"
    ),
    "Referer": "https://polyhaven.com/",
}

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ENV = os.path.join(ROOT, "environments")

# rock key -> (asset id, output stem)
ROCKS = {
    "rock_01": "moon_rock_01",
    "rock_02": "moon_rock_02",
    "rock_03": "moon_rock_03",
    "rock_04": "moon_rock_04",
    "rock_05": "moon_rock_05",
    "rock_06": "moon_rock_06",
    "rock_07": "moon_rock_07",
}

# texture key -> (asset id, output stem)
TEXTURES = {
    "lunar_ground_01": "moon_01",
    "lunar_ground_02": "moon_02",
    "lunar_ground_03": "moon_03",
    "lunar_ground_04": "moon_04",
    "lunar_dust_01": "moon_dusted_01",
    "lunar_flat_01": "moon_flat_macro_01",
}


def http_get(url: str, tries: int = 3) -> bytes:
    last = None
    for i in range(tries):
        try:
            req = urllib.request.Request(url, headers=UA)
            with urllib.request.urlopen(req, timeout=90) as r:
                return r.read()
        except Exception as exc:  # noqa: BLE001
            last = exc
            time.sleep(1.5 * (i + 1))
    raise RuntimeError(f"GET failed: {url}: {last}")


def save(blob: bytes, path: str) -> dict:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as fh:
        fh.write(blob)
    return {
        "path": os.path.relpath(path, ROOT).replace("\\", "/"),
        "bytes": len(blob),
        "sha256": hashlib.sha256(blob).hexdigest(),
    }


def api(path: str) -> dict:
    return json.loads(http_get(f"https://api.polyhaven.com/{path}"))


def main() -> int:
    res = "1k"
    if "--res" in sys.argv:
        res = sys.argv[sys.argv.index("--res") + 1]

    manifest = {"generated_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                "source": "Poly Haven (polyhaven.com)", "license": "CC0 1.0",
                "downloads": []}

    # ---- rocks: glTF package (mesh + textures, self contained) ----------------
    for key, asset in ROCKS.items():
        info = api(f"info/{asset}")
        files = api(f"files/{asset}")
        entry = {
            "key": key,
            "kind": "mesh",
            "asset_id": asset,
            "title": info["name"],
            "page_url": f"https://polyhaven.com/a/{asset}",
            "authors": info.get("authors", {}),
            "license": "CC0 1.0 (Poly Haven)",
            "dimensions_mm": info.get("dimensions"),
            "files": [],
        }
        pkg = files["gltf"][res]["gltf"]          # {"url", "md5", "size", "include": {...}}
        pkgdir = os.path.join(ENV, "assets", "meshes", "original", "gltf", key)
        target = os.path.join(pkgdir, f"{key}.gltf")
        entry["files"].append({"url": pkg["url"], "role": "gltf",
                               **save(http_get(pkg["url"]), target)})
        for rel, meta in pkg.get("include", {}).items():
            # keep the relative layout (moon_rock_01.bin, textures/*.jpg) so the
            # .gltf keeps resolving its buffers/textures after renaming
            target = os.path.join(pkgdir, rel.replace("/", os.sep))
            role = os.path.splitext(rel)[0].split("_")[-1]
            entry["files"].append({"url": meta["url"], "role": role,
                                   **save(http_get(meta["url"]), target)})
        manifest["downloads"].append(entry)
        print(f"[rock] {key} <- {asset} ({len(entry['files'])} files)", flush=True)

    # ---- textures: 2k jpg diffuse (+ 1k normal / arm as optional) ------------
    for key, asset in TEXTURES.items():
        info = api(f"info/{asset}")
        files = api(f"files/{asset}")
        entry = {
            "key": key,
            "kind": "texture",
            "asset_id": asset,
            "title": info["name"],
            "page_url": f"https://polyhaven.com/a/{asset}",
            "authors": info.get("authors", {}),
            "license": "CC0 1.0 (Poly Haven)",
            "tile_size_m": (info.get("dimensions") or [None])[0],
            "files": [],
        }
        for role, folder, r in (("diffuse", "jpg", "2k"), ("normal_gl", "jpg", "1k"),
                                ("rough", "jpg", "1k")):
            try:
                f = files[{"diffuse": "Diffuse", "normal_gl": "nor_gl", "rough": "Rough"}[role]][r][folder]
            except KeyError:
                continue
            target = os.path.join(ENV, "assets", "textures", f"{key}_{role[:4]}_{r}{os.path.splitext(f['url'])[1]}")
            entry["files"].append({"url": f["url"], "role": role,
                                   **save(http_get(f["url"]), target)})
        manifest["downloads"].append(entry)
        print(f"[tex ] {key} <- {asset} ({len(entry['files'])} files)", flush=True)

    out = os.path.join(ENV, "design", "download_manifest.json")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w", encoding="utf-8") as fh:
        json.dump(manifest, fh, indent=2, ensure_ascii=False)
    total = sum(f["bytes"] for d in manifest["downloads"] for f in d["files"])
    print(f"done: {len(manifest['downloads'])} assets, {total/1e6:.2f} MB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
