"""Simulated cargo handoff and straight departure on the lunar delivery ground."""

from contextlib import nullcontext
import time

import mujoco
import numpy as np


VIEWER_FRAME_S = 0.04


def unload_cargo(model, data, window=None, *, playback_rate: float = 1.0) -> dict:
    """Transfer the cargo to its feet, then drive the rover clear and stop."""
    rover_joint = data.joint("rover_pose")
    cargo_joint = data.joint("cargo_pose")
    rover, cargo = (model.body(name).id for name in ("rover", "cargo"))
    ground = model.geom("ground").id
    lock = model.equality("cargo_lock").id
    feet = [model.geom(f"col_leg_{corner}_foot").id for corner in ("fl", "fr", "rl", "rr")]
    legs = [model.actuator(f"extend_{axle}_{side}").id
            for axle in ("front", "rear") for side in ("left", "right")]
    drives = [model.actuator(f"drive_{side}_{axle}").id
              for axle in ("front", "middle", "rear") for side in ("left", "right")]
    steering = [model.actuator(f"steer_act_{side}_front").id for side in ("left", "right")]
    parts = {body: {gid for gid in range(model.ngeom) if model.geom_contype[gid]
                    and model.body_rootid[model.geom_bodyid[gid]] == body}
             for body in (rover, cargo)}
    rocks = {gid for gid in range(model.ngeom) if model.geom(gid).name.startswith("col_R")}
    weight = float(model.body_subtreemass[cargo] * abs(model.opt.gravity[2]))
    cargo_start = cargo_joint.qpos[:3].copy()
    rover_start = rover_joint.qpos[:2].copy()
    yaw_axis = data.body(rover).xmat.reshape(3, 3)[:2, 0].copy()
    initial_time = data.time
    wall_start = time.monotonic()
    phases = {}
    force = np.zeros(6)
    min_departure_clearance = float("inf")
    next_frame_time = initial_time

    def support():
        normal_load = dict.fromkeys(feet, 0.0)
        for index, contact in enumerate(data.contact):
            first, second = map(int, contact.geom)
            foot = second if first == ground else first if second == ground else -1
            if foot in normal_load:
                mujoco.mj_contactForce(model, data, index, force)
                normal_load[foot] += float(force[0])
        return list(normal_load.values())

    def supported(loads):
        return min(loads) >= 1.0 and sum(loads) >= 0.8 * weight

    def clearance():
        return min(mujoco.mj_geomDistance(model, data, a, b, 3.0, None)
                   for a in parts[rover] for b in parts[cargo])

    def separation():
        return float((rover_joint.qpos[:2] - rover_start) @ yaw_axis)

    def advance(phase, goal, timeout, *, hold=0.4, departing=False):
        nonlocal min_departure_clearance, next_frame_time
        phase_start = data.time
        phases[phase] = float(phase_start)
        stable_since = None
        while data.time - phase_start < timeout:
            if window and not window.is_running():
                return "viewer_closed"
            loads = support()
            if departing:
                min_departure_clearance = min(min_departure_clearance, clearance())
                if (not supported(loads) or min_departure_clearance < 0.02
                        or np.linalg.norm(cargo_joint.qpos[:2] - cargo_start[:2]) > 0.03):
                    return "cargo_support_or_clearance_lost"
            if any(rocks.intersection(contact) and (parts[rover] | parts[cargo]).intersection(contact)
                   for contact in data.contact.geom):
                return "rock_contact"
            if goal(loads):
                if stable_since is None:
                    stable_since = data.time
                if data.time - stable_since >= hold - 1e-8:
                    return None
            else:
                stable_since = None
            refresh = window and data.time >= next_frame_time - 1e-8
            if refresh:
                window.set_texts((
                    None, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT,
                    "Delivery phase\nFoot loads (N)\nCargo lock\nRover advance",
                    f"{phase}\n{' / '.join(f'{load:.1f}' for load in loads)}"
                    f"\n{'LOCKED' if data.eq_active[lock] else 'RELEASED'}\n{separation():.2f} m",
                ))
            with window.lock() if window else nullcontext():
                mujoco.mj_step(model, data, nstep=round(0.02 / model.opt.timestep))
                mujoco.mj_forward(model, data)
            if window:
                if refresh:
                    window.sync()
                    next_frame_time += VIEWER_FRAME_S * playback_rate
                elapsed = (data.time - initial_time) / playback_rate
                time.sleep(max(0.0, wall_start + elapsed - time.monotonic()))
        return f"{phase}_timeout"

    def settled():
        return np.linalg.norm(cargo_joint.qvel) < 0.02

    with window.lock() if window else nullcontext():
        data.ctrl[drives + steering] = 0.0
        data.ctrl[legs] = 0.32
        if window:
            window.user_scn.ngeom = 0
            window.cam.lookat[:] = (cargo_start[0] + 0.65, cargo_start[1], 0.55)
            window.cam.distance = 5.2
            window.cam.azimuth = 105.0
            window.cam.elevation = -22.0
    reason = advance("Support cargo", lambda loads: supported(loads) and settled(), 3.0)
    if reason is None:
        with window.lock() if window else nullcontext():
            data.eq_active[lock] = False
        reason = advance("Release latch", lambda loads: supported(loads) and settled(), 2.0)
    if reason is None:
        with window.lock() if window else nullcontext():
            data.ctrl[legs] = 0.48
        reason = advance("Lift cargo", lambda loads: supported(loads) and settled()
                         and cargo_joint.qpos[2] - cargo_start[2] >= 0.12
                         and clearance() >= 0.07, 4.0)
    if reason is None:
        with window.lock() if window else nullcontext():
            data.ctrl[drives] = 1.4
        reason = advance("Drive clear", lambda loads: separation() >= 2.0, 9.0,
                         hold=0.0, departing=True)
    with window.lock() if window else nullcontext():
        data.ctrl[drives] = 0.0
    if reason is None:
        reason = advance("Final stop", lambda loads: supported(loads) and settled()
                         and np.linalg.norm(rover_joint.qvel) < 0.02
                         and clearance() >= 0.50, 3.0, departing=True)
    success = reason is None
    if window and window.is_running():
        window.set_texts((None, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, "Delivery",
                          "Cargo supported - Rover stopped" if success else f"Stopped: {reason}"))
    return {
        "success": success, "reason": "cargo_delivered" if success else reason,
        "phase_start_s": phases, "final_cargo_locked": bool(data.eq_active[lock]),
        "foot_loads_n": support(), "cargo_lift_m": float(cargo_joint.qpos[2] - cargo_start[2]),
        "cargo_drift_m": float(np.linalg.norm(cargo_joint.qpos[:2] - cargo_start[:2])),
        "rover_advance_m": separation(), "final_rover_xyz_m": rover_joint.qpos[:3].tolist(),
        "final_rover_speed_m_s": float(np.linalg.norm(rover_joint.qvel[:3])),
        "final_clearance_m": clearance(),
        "min_departure_clearance_m": min_departure_clearance if np.isfinite(min_departure_clearance) else None,
    }
