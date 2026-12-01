"""Authenticated, one-degree diagnostic for checking DH-positive joint motion."""

import atexit
from pathlib import Path

from flask import render_template
from waitress import serve

from robot_arm.config import RobotConfig
from robot_arm.kinematics.motor_mapping import motor_positions_for_joint_angles
from robot_arm.runtime import create_hardware_runtime, create_simulated_runtime
from robot_arm.web.app import create_app


_DEFAULT_CONFIG = RobotConfig(
    mode="simulation",
    calibration_path=Path("data/direction-check-calibration.json"),
)


def joint_motor_deltas(axis, config=_DEFAULT_CONFIG):
    """Return user-position deltas for a positive one-degree DH joint step."""
    if type(axis) is not int or axis not in range(1, 7):
        raise ValueError("Joint number must be from 1 to 6")
    joint_delta = [0.0] * 6
    joint_delta[axis - 1] = 1.0
    return motor_positions_for_joint_angles(
        joint_delta,
        gear_ratios=config.joint_gear_ratios,
        direction_signs=config.motor_direction_signs,
        zero_offsets_degrees=(0.0,) * 6,
    )


def register_direction_check_page(flask_app):
    @flask_app.get("/joint-direction-check")
    def direction_check_page():
        return render_template("direction_check.html", axes=range(1, 7))


if __name__ == "__main__":
    config = RobotConfig.from_env()
    runtime = (
        create_hardware_runtime(config)
        if config.mode == "hardware"
        else create_simulated_runtime(config)
    )
    app = create_app(runtime)
    register_direction_check_page(app)
    atexit.register(runtime.close)
    try:
        serve(app, host=config.web_host, port=config.web_port, threads=2)
    finally:
        runtime.close()
else:
    runtime = create_simulated_runtime(_DEFAULT_CONFIG)
    app = create_app(runtime)
    register_direction_check_page(app)
    atexit.register(runtime.close)
