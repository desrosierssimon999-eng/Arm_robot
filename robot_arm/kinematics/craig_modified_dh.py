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
    """Raised when the requested Cartesian target cannot be solved."""


class JointMotionLimitError(ValueError):
    """Raised when a Cartesian target requires too much joint motion."""


def forward_kinematics(joint_angles):
    """Return the full base-to-tool 4x4 transform for six angles in radians."""
    return _forward_kinematics_and_points(joint_angles)[0]


def _forward_kinematics_and_points(joint_angles):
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
    return tuple(tuple(row) for row in transform), tuple(points)


def forward_kinematics_xyz(joint_angles):
    """Return the tool XYZ position for six joint angles in radians."""
    transform = forward_kinematics(joint_angles)
    return tuple(transform[row][3] for row in range(3))


def forward_kinematics_points(joint_angles):
    """Return base and DH-frame XYZ points using Craig modified DH, with radians."""
    return _forward_kinematics_and_points(joint_angles)[1]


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


def _solve_6x6(matrix, vector):
    augmented = [list(row) + [value] for row, value in zip(matrix, vector)]
    for column in range(6):
        pivot = max(range(column, 6), key=lambda row: abs(augmented[row][column]))
        if abs(augmented[pivot][column]) < 1e-12:
            raise UnreachableTargetError("Inverse kinematics is singular")
        augmented[column], augmented[pivot] = augmented[pivot], augmented[column]

        divisor = augmented[column][column]
        augmented[column] = [value / divisor for value in augmented[column]]
        for row in range(6):
            if row == column:
                continue
            factor = augmented[row][column]
            augmented[row] = [
                augmented[row][index] - factor * augmented[column][index]
                for index in range(7)
            ]

    return tuple(augmented[row][6] for row in range(6))


def _orientation_error(current_rotation, target_rotation):
    """Return the small-angle rotation vector between two rotation matrices."""
    error = [0.0, 0.0, 0.0]
    for column in range(3):
        current_axis = [current_rotation[row][column] for row in range(3)]
        target_axis = [target_rotation[row][column] for row in range(3)]
        cross = (
            current_axis[1] * target_axis[2] - current_axis[2] * target_axis[1],
            current_axis[2] * target_axis[0] - current_axis[0] * target_axis[2],
            current_axis[0] * target_axis[1] - current_axis[1] * target_axis[0],
        )
        for axis in range(3):
            error[axis] += 0.5 * cross[axis]
    return tuple(error)


def grasp_orientation(name):
    """Return a fixed tool orientation for a cardinal approach direction."""
    if not isinstance(name, str):
        raise ValueError(
            "Approach must be left, right, front, back, top, or bottom"
        )
    orientations = {
        "top": (
            (1.0, 0.0, 0.0),
            (0.0, -1.0, 0.0),
            (0.0, 0.0, -1.0),
        ),
        "bottom": (
            (1.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            (0.0, 0.0, 1.0),
        ),
        "right": (
            (0.0, 0.0, 1.0),
            (1.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
        ),
        "left": (
            (0.0, 0.0, -1.0),
            (-1.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
        ),
        "front": (
            (1.0, 0.0, 0.0),
            (0.0, 0.0, 1.0),
            (0.0, -1.0, 0.0),
        ),
        "back": (
            (1.0, 0.0, 0.0),
            (0.0, 0.0, -1.0),
            (0.0, 1.0, 0.0),
        ),
    }
    try:
        return orientations[name]
    except KeyError as error:
        raise ValueError(
            "Approach must be left, right, front, back, top, or bottom"
        ) from error


def tool_rotation_from_direction(direction, roll_degrees=0.0):
    """Build a tool rotation from its local +Z direction and local-axis roll."""
    if (
        not isinstance(direction, (tuple, list))
        or len(direction) != 3
        or any(
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            for value in direction
        )
    ):
        raise ValueError("Tool direction must contain three finite numbers")
    if (
        isinstance(roll_degrees, bool)
        or not isinstance(roll_degrees, (int, float))
        or not math.isfinite(roll_degrees)
    ):
        raise ValueError("Tool roll must be a finite number of degrees")

    magnitude = math.sqrt(sum(value * value for value in direction))
    if magnitude <= 1e-12:
        raise ValueError("Tool direction must not be the zero vector")
    tool_z = tuple(value / magnitude for value in direction)

    reference = min(
        ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
        key=lambda axis: abs(sum(axis[index] * tool_z[index] for index in range(3))),
    )
    tool_x = (
        reference[1] * tool_z[2] - reference[2] * tool_z[1],
        reference[2] * tool_z[0] - reference[0] * tool_z[2],
        reference[0] * tool_z[1] - reference[1] * tool_z[0],
    )
    x_magnitude = math.sqrt(sum(value * value for value in tool_x))
    tool_x = tuple(value / x_magnitude for value in tool_x)
    tool_y = (
        tool_z[1] * tool_x[2] - tool_z[2] * tool_x[1],
        tool_z[2] * tool_x[0] - tool_z[0] * tool_x[2],
        tool_z[0] * tool_x[1] - tool_z[1] * tool_x[0],
    )
    roll = math.radians(roll_degrees % 360.0)
    cosine, sine = math.cos(roll), math.sin(roll)
    rolled_x = tuple(
        cosine * tool_x[index] + sine * tool_y[index] for index in range(3)
    )
    rolled_y = tuple(
        -sine * tool_x[index] + cosine * tool_y[index] for index in range(3)
    )
    tool_x, tool_y = rolled_x, rolled_y
    axes = (tool_x, tool_y, tool_z)
    return tuple(
        tuple(axes[column][row] for column in range(3))
        for row in range(3)
    )


def inverse_kinematics_pose(
    target_xyz,
    target_rotation,
    current_joint_angles,
    tolerance_mm=0.25,
    orientation_tolerance_radians=0.01,
    max_iterations=150,
    max_joint_change_degrees=60,
    enforce_joint_change_limit=True,
):
    """Solve tool position and orientation using 6x6 damped least squares."""
    if len(target_xyz) != 3 or len(target_rotation) != 3:
        raise ValueError("Pose target requires XYZ and a 3x3 rotation matrix")
    if any(len(row) != 3 for row in target_rotation) or len(current_joint_angles) != 6:
        raise ValueError("Pose target requires a 3x3 rotation matrix and six angles")
    if not all(
        math.isfinite(value)
        for value in (
            *target_xyz,
            *(value for row in target_rotation for value in row),
            *current_joint_angles,
            max_joint_change_degrees,
        )
    ):
        raise ValueError("Target and joint angles must be finite")
    if max_joint_change_degrees <= 0.0:
        raise ValueError("Maximum joint change must be greater than zero")

    target_position = tuple(float(value) for value in target_xyz)
    target_rotation = tuple(tuple(float(value) for value in row) for row in target_rotation)
    angles = [float(value) for value in current_joint_angles]
    starting_angles = tuple(angles)
    damping = 0.05
    finite_difference = 1e-5
    orientation_length_scale = 100.0
    max_joint_change = math.radians(max_joint_change_degrees)
    max_joint_step = min(math.radians(8.0), max_joint_change)

    for _ in range(max_iterations):
        transform = forward_kinematics(angles)
        position = tuple(transform[row][3] for row in range(3))
        rotation = tuple(tuple(transform[row][col] for col in range(3)) for row in range(3))
        position_error = tuple(
            target_position[axis] - position[axis] for axis in range(3)
        )
        rotation_error = _orientation_error(rotation, target_rotation)
        position_norm = math.sqrt(sum(component * component for component in position_error))
        rotation_norm = math.sqrt(sum(component * component for component in rotation_error))
        if (
            position_norm <= tolerance_mm
            and rotation_norm <= orientation_tolerance_radians
        ):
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

        jacobian = [[0.0] * 6 for _ in range(6)]
        for joint in range(6):
            plus_angles = angles.copy()
            minus_angles = angles.copy()
            plus_angles[joint] += finite_difference
            minus_angles[joint] -= finite_difference
            plus_transform = forward_kinematics(plus_angles)
            minus_transform = forward_kinematics(minus_angles)
            plus_rotation = tuple(
                tuple(plus_transform[row][col] for col in range(3))
                for row in range(3)
            )
            minus_rotation = tuple(
                tuple(minus_transform[row][col] for col in range(3))
                for row in range(3)
            )
            rotation_delta = _orientation_error(minus_rotation, plus_rotation)
            for axis in range(3):
                jacobian[axis][joint] = (
                    plus_transform[axis][3] - minus_transform[axis][3]
                ) / (2.0 * finite_difference)
                jacobian[axis + 3][joint] = (
                    rotation_delta[axis]
                    * orientation_length_scale
                    / (2.0 * finite_difference)
                )

        error = (
            *position_error,
            *(component * orientation_length_scale for component in rotation_error),
        )
        normal_matrix = [
            [
                sum(
                    jacobian[row][joint] * jacobian[col][joint]
                    for joint in range(6)
                )
                + (damping * damping if row == col else 0.0)
                for col in range(6)
            ]
            for row in range(6)
        ]
        correction = _solve_6x6(normal_matrix, error)
        joint_steps = [
            sum(jacobian[axis][joint] * correction[axis] for axis in range(6))
            for joint in range(6)
        ]
        largest_step = max(abs(step) for step in joint_steps)
        if largest_step > max_joint_step:
            scale = max_joint_step / largest_step
            joint_steps = [step * scale for step in joint_steps]
        for joint in range(6):
            angles[joint] += joint_steps[joint]

    transform = forward_kinematics(angles)
    final_position = tuple(transform[row][3] for row in range(3))
    remaining = math.sqrt(
        sum((target_position[axis] - final_position[axis]) ** 2 for axis in range(3))
    )
    final_rotation = tuple(
        tuple(transform[row][col] for col in range(3)) for row in range(3)
    )
    remaining_orientation = math.sqrt(
        sum(
            component * component
            for component in _orientation_error(final_rotation, target_rotation)
        )
    )
    raise UnreachableTargetError(
        f"Pose did not converge; remaining position error is {remaining:.2f} mm "
        f"and orientation error is {remaining_orientation:.4f} rad"
    )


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
        position = forward_kinematics_xyz(angles)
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
            plus_position = forward_kinematics_xyz(plus_angles)
            minus_position = forward_kinematics_xyz(minus_angles)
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

    final_position = forward_kinematics_xyz(angles)
    remaining = math.sqrt(
        sum((target[axis] - final_position[axis]) ** 2 for axis in range(3))
    )
    raise UnreachableTargetError(
        f"Target did not converge; remaining error is {remaining:.2f} mm"
    )
