"""Commands for the six-wheel skid-steer drivetrain."""


def set_wheel_rates(model, data, left_rad_s: float, right_rad_s: float) -> None:
    for side, rate in (("left", left_rad_s), ("right", right_rad_s)):
        for position in ("front", "middle", "rear"):
            actuator_id = model.actuator(f"drive_{side}_{position}").id
            data.ctrl[actuator_id] = rate
