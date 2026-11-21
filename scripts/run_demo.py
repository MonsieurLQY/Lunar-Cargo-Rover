"""Exercise the preloaded rover in the initial flat scene."""

import argparse

import mujoco
from mujoco import viewer

from controllers.drive import set_wheel_rates
from simulation.scene import load_scene


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--viewer", action="store_true", help="Open the interactive viewer")
    args = parser.parse_args()
    model, data = load_scene()
    lock_id = model.equality("cargo_lock").id
    initial_x = float(data.body("rover").xpos[0])
    initial_cargo_offset = data.body("cargo").xpos - data.body("rover").xpos
    for name in ("lidar_front_top", "lidar_front_down", "lidar_rear"):
        model.site(name)
    for name in ("camera_front", "camera_rear"):
        model.camera(name)
    if not data.eq_active[lock_id]:
        raise RuntimeError("Cargo lock is inactive at startup.")

    set_wheel_rates(model, data, 2.0, 2.0)
    for _ in range(1000):
        mujoco.mj_step(model, data)
    distance = float(data.body("rover").xpos[0]) - initial_x
    cargo_offset = data.body("cargo").xpos - data.body("rover").xpos
    if distance < 0.1 or max(abs(cargo_offset - initial_cargo_offset)) > 0.03:
        raise RuntimeError("Expected the rover and its locked cargo to move together.")
    set_wheel_rates(model, data, 0.0, 0.0)
    print(f"平地检查通过。车体前进 {distance:.2f} m，货舱锁定正常。")

    if args.viewer:
        viewer.launch(model, data)


if __name__ == "__main__":
    main()
