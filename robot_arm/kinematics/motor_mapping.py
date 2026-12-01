"""Pure conversion between joint angles and motor encoder positions."""

import math


def _validate_six(values, name):
    if len(values) != 6:
        raise ValueError(f"Exactly six {name} values are required")
    if any(isinstance(value, bool) for value in values) or not all(
        math.isfinite(value) for value in values
    ):
        raise ValueError(f"All {name} values must be finite")


def joint_angles_from_motor_positions(
    motor_positions,
    *,
    gear_ratios,
    direction_signs,
    zero_offsets_degrees,
):
    """Convert six motor positions to six joint angles in degrees."""
    _validate_six(motor_positions, "motor positions")
    _validate_six(gear_ratios, "gear ratios")
    _validate_six(direction_signs, "motor direction signs")
    _validate_six(zero_offsets_degrees, "zero offsets")
    if any(ratio <= 0 for ratio in gear_ratios):
        raise ValueError("Gear ratios must be positive")
    if any(type(sign) is not int or sign not in (-1, 1) for sign in direction_signs):
        raise ValueError("Motor direction signs must be -1 or 1")

    signed_angles = tuple(
        position * sign / ratio
        for position, sign, ratio in zip(
            motor_positions, direction_signs, gear_ratios
        )
    )
    return (
        signed_angles[0] + zero_offsets_degrees[0],
        signed_angles[1] + zero_offsets_degrees[1],
        signed_angles[2] + zero_offsets_degrees[2],
        signed_angles[3] + zero_offsets_degrees[3],
        (signed_angles[4] - signed_angles[5]) / 2.0 + zero_offsets_degrees[4],
        (signed_angles[4] + signed_angles[5]) / 2.0 + zero_offsets_degrees[5],
    )


def motor_positions_for_joint_angles(
    joint_angles_degrees,
    *,
    gear_ratios,
    direction_signs,
    zero_offsets_degrees,
):
    """Convert six joint angles in degrees to six motor positions."""
    _validate_six(joint_angles_degrees, "joint angles")
    _validate_six(gear_ratios, "gear ratios")
    _validate_six(direction_signs, "motor direction signs")
    _validate_six(zero_offsets_degrees, "zero offsets")
    if any(ratio <= 0 for ratio in gear_ratios):
        raise ValueError("Gear ratios must be positive")
    if any(type(sign) is not int or sign not in (-1, 1) for sign in direction_signs):
        raise ValueError("Motor direction signs must be -1 or 1")

    relative = tuple(
        angle - offset
        for angle, offset in zip(joint_angles_degrees, zero_offsets_degrees)
    )
    return (
        relative[0] * direction_signs[0] * gear_ratios[0],
        relative[1] * direction_signs[1] * gear_ratios[1],
        relative[2] * direction_signs[2] * gear_ratios[2],
        relative[3] * direction_signs[3] * gear_ratios[3],
        (relative[4] + relative[5]) * direction_signs[4] * gear_ratios[4],
        (relative[5] - relative[4]) * direction_signs[5] * gear_ratios[5],
    )
