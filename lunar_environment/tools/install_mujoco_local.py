r"""Install MuJoCo (and the viewer dependencies) into a local ``_deps`` folder.

This is a fallback for environments where ``pip install`` cannot write to its
temp directory (e.g. a sandboxed session): it downloads the wheels straight from
PyPI and extracts them, instead of letting pip unpack/install them.

Usage:
    python tools/install_mujoco_local.py            # default set, mujoco 3.17.0
    python tools/install_mujoco_local.py mujoco==3.17.0 glfw absl-py etils

Then run with:
    set PYTHONPATH=%CD%\_deps
    python -m mujoco.viewer --mjcf=environments/scene_physics_check.xml

On a normal machine just use pip instead:
    python -m pip install mujoco==3.17.0 glfw absl-py etils
"""
from __future__ import annotations

import io
import json
import os
import sys
import urllib.request
import zipfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEPS = os.path.join(ROOT, "_deps")
UA = {"User-Agent": "Mozilla/5.0"}

DEFAULT = ["mujoco==3.17.0", "glfw", "absl-py", "etils"]


def get_json(url: str):
    req = urllib.request.Request(url, headers=UA)
    with urllib.request.urlopen(req, timeout=120) as resp:
        return json.loads(resp.read())


def pick_wheel(files: list[dict]):
    names = [f for f in files if f["filename"].endswith(".whl")]
    for pref in ("cp312-cp312-win_amd64", "cp312-abi3-win_amd64", "win_amd64", "py3-none-any"):
        for f in names:
            if pref in f["filename"]:
                return f
    for f in names:
        if "win32" in f["filename"] or "any" in f["filename"]:
            return f
    return names[0] if names else None


def install(spec: str) -> None:
    name, _, version = spec.partition("==")
    meta = get_json(f"https://pypi.org/pypi/{name}/json")
    version = version or meta["info"]["version"]
    wheel = pick_wheel(meta["releases"][version])
    if not wheel:
        print(f"[skip] {name} {version}: no wheel")
        return
    print(f"[get ] {name} {version}: {wheel['filename']} ({wheel['size'] // 1024} KB)")
    req = urllib.request.Request(wheel["url"], headers=UA)
    with urllib.request.urlopen(req, timeout=180) as resp:
        blob = resp.read()
    os.makedirs(DEPS, exist_ok=True)
    with zipfile.ZipFile(io.BytesIO(blob)) as zf:
        zf.extractall(DEPS)


def main(argv: list[str]) -> int:
    for spec in (argv or DEFAULT):
        install(spec)
    sys.path.insert(0, DEPS)
    try:
        import glfw
        import mujoco
        print(f"OK: mujoco {mujoco.__version__}, glfw {glfw.__version__} -> {DEPS}")
        print("run:  set PYTHONPATH=%CD%\\_deps  &&  python -m mujoco.viewer "
              "--mjcf=environments/scene_physics_check.xml")
    except Exception as exc:  # noqa: BLE001
        print("import check failed:", exc)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
