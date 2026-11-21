"""Load the assembled MuJoCo model from the repository."""

from pathlib import Path

import mujoco


def load_scene() -> tuple[mujoco.MjModel, mujoco.MjData]:
    model_path = Path(__file__).resolve().parents[1] / "models" / "rover.xml"
    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    return model, data
