"""Forward and inverse kinematics for the arm's supplied DH model."""

import math


# Craig modified-DH rows in table order:
# (alpha_i degrees, a_i mm, theta_i offset degrees, d_i mm).
# For the confirmed incoming-row convention:
# A_i = Rx(alpha_i) Tx(a_i) Rz(q_i + theta_i_offset) Tz(d_i).
DH_PARAMETERS = (
    (0.0, 0.0, 0.0, 287.87),
    (-90.0, 20.174, -90.0, 0.0),
    (0.0, 260.986, 0.0, 0.0),
    (-90.0, 19.219, 0.0, 260.753),  # Changed alpha_4 from 0.0 to -90.0
    (90.0, 0.0, 0.0, 0.0),
    (-90.0, 0.0, 180.0, 74.745),
)


class UnreachableTargetError(ValueError):
    """Raised when the requested Cartesian position cannot be solved."""


class JointMotionLimitError(ValueError):
    """Raised when an XYZ target requires too much joint motion."""


def forward_kinematics(joint_angles):
    """Return the end-effector XYZ position for six joint angles in radians."""
    return forward_kinematics_points(joint_angles)[-1]


def forward_kinematics_points(joint_angles):
    """Return base and DH-frame XYZ points using Craig modified DH, with radians."""
    if len(joint_angles) != 6:
        raise ValueError("Exactly six joint angles are required")

    transform = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
    points = [(0.0, 0.0, 0.0)]

    for angle, (alpha_deg, a, theta_offset_deg, d) in zip(
        joint_angles, DH_PARAMETERS
    ):
        alpha = math.radians(alpha_deg)
        theta = angle + math.radians(theta_offset_deg)
        ct, st = math.cos(theta), math.sin(theta)
        ca, sa = math.cos(alpha), math.sin(alpha)
        dh_transform = (
            (ct, -st, 0.0, a),
            (st * ca, ct * ca, -sa, -d * sa),
            (st * sa, ct * sa, ca, d * ca),
            (0.0, 0.0, 0.0, 1.0),
        )
        transform = [
            [
                sum(transform[row][k] * dh_transform[k][col] for k in range(4))
                for col in range(4)
            ]
            for row in range(4)
        ]

        points.append(tuple(transform[row][3] for row in range(3)))

    return tuple(points)


def _solve_3x3(matrix, vector):
    augmented = [list(row) + [value] for row, value in zip(matrix, vector)]
    for column in range(3):
        pivot = max(range(column, 3), key=lambda row: abs(augmented[row][column]))
        if abs(augmented[pivot][column]) < 1e-12:
            raise UnreachableTargetError("Inverse kinematics is singular")
        augmented[column], augmented[pivot] = augmented[pivot], augmented[column]

        divisor = augmented[column][column]
        augmented[column] = [value / divisor for value in augmented[column]]
        for row in range(3):
            if row == column:
                continue
            factor = augmented[row][column]
            augmented[row] = [
                augmented[row][index] - factor * augmented[column][index]
                for index in range(4)
            ]

    return tuple(augmented[row][3] for row in range(3))


def inverse_kinematics_xyz(
    target_xyz,
    current_joint_angles,
    tolerance_mm=0.25,
    max_iterations=100,
    max_joint_change_degrees=30,
    enforce_joint_change_limit=True,
):
    """Solve XYZ translation using all six joints; tool orientation may change.

    The returned tuple contains six angles in radians. Damped least squares
    distributes translation across all joints, subject to a per-joint change
    limit relative to the starting pose. Set enforce_joint_change_limit to
    False to return an over-limit candidate for preview only.
    """
    if len(target_xyz) != 3 or len(current_joint_angles) != 6:
        raise ValueError("XYZ target and six current joint angles are required")
    if not all(
        math.isfinite(value)
        for value in (*target_xyz, *current_joint_angles, max_joint_change_degrees)
    ):
        raise ValueError("Target and joint angles must be finite")
    if max_joint_change_degrees <= 0.0:
        raise ValueError("Maximum joint change must be greater than zero")

    target = tuple(float(value) for value in target_xyz)
    angles = [float(value) for value in current_joint_angles]
    starting_angles = tuple(angles)
    damping = 0.05
    finite_difference = 1e-5
    max_joint_change = math.radians(max_joint_change_degrees)
    max_joint_step = min(math.radians(8.0), max_joint_change)

    for _ in range(max_iterations):
        position = forward_kinematics(angles)
        error = tuple(target[axis] - position[axis] for axis in range(3))
        error_norm = math.sqrt(sum(component * component for component in error))
        if error_norm <= tolerance_mm:
            joint_changes = tuple(
                angles[joint] - starting_angles[joint] for joint in range(6)
            )
            largest_change = max(range(6), key=lambda joint: abs(joint_changes[joint]))
            if (
                enforce_joint_change_limit
                and abs(joint_changes[largest_change]) > max_joint_change + 1e-12
            ):
                raise JointMotionLimitError(
                    f"Target requires joint {largest_change + 1} to change by "
                    f"{math.degrees(joint_changes[largest_change]):.2f} degrees; "
                    f"limit is {max_joint_change_degrees:.2f} degrees"
                )
            return tuple(angles)

        jacobian = [[0.0] * 6 for _ in range(3)]
        for joint in range(6):
            plus_angles = angles.copy()
            minus_angles = angles.copy()
            plus_angles[joint] += finite_difference
            minus_angles[joint] -= finite_difference
            plus_position = forward_kinematics(plus_angles)
            minus_position = forward_kinematics(minus_angles)
            for axis in range(3):
                jacobian[axis][joint] = (
                    plus_position[axis] - minus_position[axis]
                ) / (2.0 * finite_difference)

        normal_matrix = [
            [
                sum(jacobian[row][joint] * jacobian[col][joint] for joint in range(6))
                + (damping * damping if row == col else 0.0)
                for col in range(3)
            ]
            for row in range(3)
        ]
        correction = _solve_3x3(normal_matrix, error)
        joint_steps = [
            sum(jacobian[axis][joint] * correction[axis] for axis in range(3))
            for joint in range(6)
        ]
        largest_step = max(abs(step) for step in joint_steps)
        if largest_step > max_joint_step:
            scale = max_joint_step / largest_step
            joint_steps = [step * scale for step in joint_steps]
        for joint in range(6):
            angles[joint] += joint_steps[joint]

    final_position = forward_kinematics(angles)
    remaining = math.sqrt(
        sum((target[axis] - final_position[axis]) ** 2 for axis in range(3))
    )
    raise UnreachableTargetError(
        f"Target did not converge; remaining error is {remaining:.2f} mm"
    )
