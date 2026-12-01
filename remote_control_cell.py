"""Compatibility entry point; use run.py for the configured deployment mode."""

import atexit
from pathlib import Path

from robot_arm.config import RobotConfig
from robot_arm.kinematics import (
    DH_PARAMETERS,
    JointMotionLimitError,
    UnreachableTargetError,
    forward_kinematics,
    forward_kinematics_points,
    inverse_kinematics_xyz,
)
from robot_arm.kinematics.motor_mapping import (
    joint_angles_from_motor_positions as _joint_angles_from_motor_positions,
    motor_positions_for_joint_angles as _motor_positions_for_joint_angles,
)
from robot_arm.runtime import create_simulated_runtime
from robot_arm.web.app import create_app


_COMPAT_CONFIG = RobotConfig(
    mode="simulation",
    calibration_path=Path("data/simulation-calibration.json"),
)
MOTOR_DIRECTION_SIGNS = _COMPAT_CONFIG.motor_direction_signs
JOINT_GEAR_RATIOS = _COMPAT_CONFIG.joint_gear_ratios
CARTESIAN_STEP_MIN_MM = _COMPAT_CONFIG.cartesian_increment_min_mm
CARTESIAN_STEP_MAX_MM = _COMPAT_CONFIG.cartesian_increment_max_mm

__all__ = [
    "DH_PARAMETERS",
    "JointMotionLimitError",
    "UnreachableTargetError",
    "forward_kinematics",
    "forward_kinematics_points",
    "inverse_kinematics_xyz",
    "CARTESIAN_STEP_MAX_MM",
    "CARTESIAN_STEP_MIN_MM",
    "JOINT_GEAR_RATIOS",
    "MOTOR_DIRECTION_SIGNS",
    "app",
    "joint_angles_from_motor_positions",
    "motor_positions_for_joint_angles",
    "runtime",
]

def joint_angles_from_motor_positions(
    motor_positions, zero_offsets_degrees=(0.0,) * 6
):
    return _joint_angles_from_motor_positions(
        motor_positions,
        gear_ratios=JOINT_GEAR_RATIOS,
        direction_signs=MOTOR_DIRECTION_SIGNS,
        zero_offsets_degrees=zero_offsets_degrees,
    )


def motor_positions_for_joint_angles(
    joint_angles, zero_offsets_degrees=(0.0,) * 6
):
    return _motor_positions_for_joint_angles(
        joint_angles,
        gear_ratios=JOINT_GEAR_RATIOS,
        direction_signs=MOTOR_DIRECTION_SIGNS,
        zero_offsets_degrees=zero_offsets_degrees,
    )


runtime = create_simulated_runtime(_COMPAT_CONFIG)
app = create_app(runtime)
atexit.register(runtime.close)


if __name__ == "__main__":
    app.run(
        host="127.0.0.1",
        port=5000,
        debug=False,
        use_reloader=False,
    )
