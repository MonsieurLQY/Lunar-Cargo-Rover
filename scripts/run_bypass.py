"""Drive the lunar rover to the right of R45 and stop near X=24 m."""

import argparse
from contextlib import nullcontext
import math
import time

import mujoco
from mujoco import viewer

from controllers.ackermann import AckermannConverter
from controllers.kinematics import wrap_to_pi
from simulation.scene import load_scene


GOAL_X = 24.0
RIGHT_OFFSET = 2.8
TURN_START_X = 7.0
TURN_LENGTH = 6.0
CONTROL_DT = 0.02


def reference(x: float, start_y: float) -> tuple[float, float, float]:
    """Return reference Y, yaw and curvature along the rightward lane change."""
    u = min(1.0, max(0.0, (x - TURN_START_X) / TURN_LENGTH))
    y = start_y - RIGHT_OFFSET * u**3 * (10.0 - 15.0 * u + 6.0 * u**2)
    slope = -RIGHT_OFFSET * 30.0 * u**2 * (1.0 - u)**2 / TURN_LENGTH
    second = -RIGHT_OFFSET * 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u) / TURN_LENGTH**2
    return y, math.atan(slope), second / (1.0 + slope**2)**1.5


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--viewer", action="store_true", help="Watch the rover drive in real time")
    args = parser.parse_args()
    model, data = load_scene("lunar")
    rover = data.body("rover")
    control = data.site("control_origin")
    start_y = float(control.xpos[1])
    obstacle = model.geom("col_R45").id
    rock_geoms = {geom for geom in range(model.ngeom) if model.geom(geom).name.startswith("col_R")}
    lock_id = model.equality("cargo_lock").id
    drives = [model.actuator(f"drive_{side}_{axle}").id
              for axle in ("front", "middle", "rear") for side in ("left", "right")]
    steering = [model.actuator(f"steer_act_{side}_front").id for side in ("left", "right")]
    converter = AckermannConverter()
    steps = round(CONTROL_DT / model.opt.timestep)
    passed_obstacle = False
    stop_time = None

    with viewer.launch_passive(model, data) if args.viewer else nullcontext() as window:
        if window:
            with window.lock():
                window.cam.lookat[:] = (13.5, 9.0, 0.0)
                window.cam.distance = 27.0
                window.cam.azimuth = 90.0
                window.cam.elevation = -65.0
        started = time.monotonic()
        while data.time < 65.0:
            if window and not window.is_running():
                return
            x, y = control.xpos[:2]
            yaw = math.atan2(control.xmat[3], control.xmat[0])
            ref_y, ref_yaw, curvature = reference(x, start_y)
            remaining = GOAL_X - rover.xpos[0]
            speed = min(0.8, max(0.12, remaining))
            if remaining <= 0.03 and stop_time is None:
                stop_time = data.time
            if stop_time is not None:
                speed = 0.0
            omega = speed * (curvature - 1.2 * (y - ref_y) * math.cos(ref_yaw)
                             - 2.5 * math.sin(wrap_to_pi(yaw - ref_yaw)))
            command = converter.convert(speed, omega, dt=CONTROL_DT)

            with window.lock() if window else nullcontext():
                data.ctrl[drives] = command.wheel_speeds
                data.ctrl[steering] = command.steering_angles
                mujoco.mj_step(model, data, nstep=steps)
                mujoco.mj_forward(model, data)
            for contact in data.contact.geom:
                if rock_geoms.intersection(contact):
                    raise RuntimeError(f"车辆碰到岩石，X={rover.xpos[0]:.2f} m。")
            if not data.eq_active[lock_id]:
                raise RuntimeError("行驶过程中货舱锁定约束已释放。")
            if rover.xpos[0] >= data.geom_xpos[obstacle][0]:
                passed_obstacle |= rover.xpos[1] < data.geom_xpos[obstacle][1] - 2.0
            if window:
                window.sync()
                time.sleep(max(0.0, started + data.time - time.monotonic()))
            if stop_time is not None and data.time - stop_time >= 1.0:
                break

        x, y = rover.xpos[:2]
        yaw_deg = math.degrees(math.atan2(rover.xmat[3], rover.xmat[0]))
        vx, vy = data.joint("rover_pose").qvel[:2]
        if (not passed_obstacle or abs(x - GOAL_X) > 0.15
                or abs(y - (start_y - RIGHT_OFFSET)) > 0.15 or abs(yaw_deg) > 3.0
                or math.hypot(vx, vy) > 0.02):
            raise RuntimeError(f"绕行未达到目标，停车位姿为 ({x:.2f}, {y:.2f}, {yaw_deg:.2f}°)。")
        print(f"从右侧绕过岩石，未碰撞。停车 X={x:.2f} m，Y={y:.2f} m，航向 {yaw_deg:.2f}°。")
        while window and window.is_running():
            window.sync()
            time.sleep(0.05)


if __name__ == "__main__":
    main()
