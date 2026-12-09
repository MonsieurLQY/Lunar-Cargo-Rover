"""Fetch candidate real-lunar-surface reference photos from NASA's image library
(images-assets.nasa.gov, public domain) and normalise them for repository use.

Images are downloaded at original resolution, then re-encoded to max 1600 px long
edge / JPEG q86 so the reference folder stays small (task 6.3).

Usage:
    python tools/fetch_nasa_refs.py            # download + resize all candidates
    python tools/fetch_nasa_refs.py --keep-all # keep every candidate (default: all)
"""
from __future__ import annotations

import json
import os
import time
import urllib.request

from PIL import Image

UA = {
    "User-Agent": (
        "Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 "
        "(KHTML, like Gecko) Chrome/126.0 Safari/537.36"
    )
}
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STAGE = os.path.join(ROOT, "_nasa_stage")

CANDIDATES = [
    "as11-40-5874", "as11-40-5878", "as11-40-5903", "as11-40-5927",
    "as11-40-5931", "as11-40-5954", "as11-44-6552",
    "as12-46-6726", "as12-47-6989", "as12-48-7133",
    "as14-64-9099",
    "as15-85-11451", "as15-85-11470", "as15-86-11601", "as15-87-11752", "as15-88-11866",
    "as16-107-17446", "as16-113-18339",
    "as17-140-21370", "as17-137-20943", "as17-146-22375",
]


def get(url: str, tries: int = 4) -> bytes:
    last = None
    for i in range(tries):
        try:
            req = urllib.request.Request(url, headers=UA)
            with urllib.request.urlopen(req, timeout=120) as r:
                return r.read()
        except Exception as exc:  # noqa: BLE001
            last = exc
            time.sleep(2.5 * (i + 1))
    raise RuntimeError(f"{url}: {last}")


def main() -> int:
    os.makedirs(STAGE, exist_ok=True)
    report = {}
    for cid in CANDIDATES:
        out = os.path.join(STAGE, f"{cid}.jpg")
        if os.path.exists(out) and os.path.getsize(out) > 20000:
            print("skip", cid, flush=True)
            continue
        url = f"https://images-assets.nasa.gov/image/{cid}/{cid}~orig.jpg"
        try:
            blob = get(url)
        except Exception as exc:  # noqa: BLE001
            print("FAIL", cid, str(exc)[:90], flush=True)
            continue
        tmp = out + ".part"
        with open(tmp, "wb") as fh:
            fh.write(blob)
        img = Image.open(tmp).convert("RGB")
        w, h = img.size
        img.thumbnail((1600, 1600), Image.LANCZOS)
        img.save(out, "JPEG", quality=86, optimize=True, progressive=True)
        os.remove(tmp)
        report[cid] = {"orig_px": [w, h], "saved_px": list(img.size),
                       "orig_url": url, "bytes": os.path.getsize(out)}
        print("ok", cid, f"{w}x{h} -> {img.size[0]}x{img.size[1]}",
              f"{os.path.getsize(out)/1e3:.0f} KB", flush=True)
        time.sleep(0.5)
    with open(os.path.join(STAGE, "_download_report.json"), "w", encoding="utf-8") as fh:
        json.dump(report, fh, indent=2)
    print("done", len(report), "candidates")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
