"""Compatibility imports for the packaged, pure Craig modified-DH model."""

from robot_arm.kinematics.craig_modified_dh import (
    DH_PARAMETERS,
    JointMotionLimitError,
    UnreachableTargetError,
    forward_kinematics,
    forward_kinematics_points,
    inverse_kinematics_xyz,
)

__all__ = [
    "DH_PARAMETERS",
    "JointMotionLimitError",
    "UnreachableTargetError",
    "forward_kinematics",
    "forward_kinematics_points",
    "inverse_kinematics_xyz",
]
