"""Load the assembled MuJoCo model from the repository."""

import json
from pathlib import Path

import mujoco


def load_scene(scene: str = "flat") -> tuple[mujoco.MjModel, mujoco.MjData]:
    root = Path(__file__).resolve().parents[1]
    lunar_dir = root / "lunar_environment" / "environments"
    model_path = {
        "flat": root / "models" / "rover.xml",
        "lunar": lunar_dir / "scene_rover_lunar.xml",
    }[scene]
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    if scene == "lunar":
        layout = json.loads((lunar_dir / "design" / "rock_layout.json").read_text(encoding="utf-8"))
        start = layout["scene"]["start"]
        for joint in ("rover_pose", "cargo_pose"):
            data.joint(joint).qpos[:2] += start
    mujoco.mj_forward(model, data)
    return model, data
