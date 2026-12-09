"""Load the assembled MuJoCo model from the repository."""

import hashlib
import json
from pathlib import Path

import mujoco


LUNAR_DIR = Path(__file__).resolve().parents[1] / "lunar_environment" / "environments"


def lunar_scene_id() -> str:
    digest = hashlib.sha256()
    for path in (LUNAR_DIR / "scene_rover_lunar.xml", LUNAR_DIR / "design" / "rock_layout.json"):
        digest.update(path.read_bytes())
    return digest.hexdigest()


def load_scene(scene: str = "flat") -> tuple[mujoco.MjModel, mujoco.MjData]:
    root = Path(__file__).resolve().parents[1]
    model_path = {
        "flat": root / "models" / "rover.xml",
        "lunar": LUNAR_DIR / "scene_rover_lunar.xml",
    }[scene]
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    if scene == "lunar":
        layout = json.loads((LUNAR_DIR / "design" / "rock_layout.json").read_text(encoding="utf-8"))
        start = layout["scene"]["start"]
        for joint in ("rover_pose", "cargo_pose"):
            data.joint(joint).qpos[:2] += start
    mujoco.mj_forward(model, data)
    return model, data
