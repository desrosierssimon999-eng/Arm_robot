import math
import unittest

from arm_kinematics import (
    JointMotionLimitError,
    UnreachableTargetError,
    forward_kinematics,
    forward_kinematics_points,
    forward_kinematics_xyz,
    grasp_orientation,
    inverse_kinematics_pose,
    inverse_kinematics_xyz,
    tool_rotation_from_direction,
)


class ArmKinematicsTests(unittest.TestCase):
    def test_forward_kinematics_uses_craig_modified_dh_reference_pose(self):
        points = forward_kinematics_points((0.0,) * 6)
        expected_points = (
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 287.87),
            (20.174, 0.0, 287.87),
            (20.174, 0.0, 548.856),
            (280.927, 0.0, 568.075),
            (280.927, 0.0, 568.075),
            (355.672, 0.0, 568.075),
        )

        self.assertEqual(len(points), len(expected_points))
        for actual, expected in zip(points, expected_points):
            for actual_coordinate, expected_coordinate in zip(actual, expected):
                self.assertAlmostEqual(actual_coordinate, expected_coordinate)

    def test_forward_kinematics_returns_full_transform(self):
        transform = forward_kinematics((0.0,) * 6)

        self.assertEqual(len(transform), 4)
        self.assertTrue(all(len(row) == 4 for row in transform))
        self.assertEqual(
            tuple(transform[row][3] for row in range(3)),
            forward_kinematics_points((0.0,) * 6)[-1],
        )
        self.assertEqual(transform[3], (0.0, 0.0, 0.0, 1.0))

    def test_forward_kinematics_points_include_base_and_end_effector(self):
        points = forward_kinematics_points((0.0,) * 6)

        self.assertEqual(len(points), 7)
        self.assertEqual(points[0], (0.0, 0.0, 0.0))
        self.assertAlmostEqual(points[1][2], 287.87)
        self.assertAlmostEqual(points[2][0], 20.174)
        self.assertAlmostEqual(points[3][2], 548.856)
        self.assertAlmostEqual(points[4][0], 280.927)
        self.assertEqual(points[-1], forward_kinematics_xyz((0.0,) * 6))

    def test_inverse_translation_shares_motion_and_limits_joint_changes(self):
        current = tuple(
            math.radians(angle)
            for angle in (0.0, -68.99, 33.74, -4.34, 3.67, 0.02)
        )
        current_xyz = forward_kinematics_xyz(current)
        target = (current_xyz[0] + 5.0, current_xyz[1], current_xyz[2])

        solved = inverse_kinematics_xyz(target, current)

        self.assertLess(math.dist(forward_kinematics_xyz(solved), target), 0.25)
        changes_degrees = tuple(
            abs(math.degrees(solved[index] - current[index])) for index in range(6)
        )
        self.assertLessEqual(max(changes_degrees), 5.0)
        self.assertGreater(changes_degrees[4], 0.02)

    def test_inverse_translation_reverses_without_large_joint_drift(self):
        current = tuple(
            math.radians(angle)
            for angle in (0.0, -68.99, 33.74, -4.34, 3.67, 0.02)
        )
        original_xyz = forward_kinematics_xyz(current)
        forward_target = (original_xyz[0] + 5.0, original_xyz[1], original_xyz[2])
        forward_solution = inverse_kinematics_xyz(forward_target, current)

        returned = inverse_kinematics_xyz(original_xyz, forward_solution)

        self.assertLess(math.dist(forward_kinematics_xyz(returned), original_xyz), 0.25)
        largest_joint_drift = max(
            abs(math.degrees(returned[index] - current[index])) for index in range(6)
        )
        self.assertLess(largest_joint_drift, 0.25)

    def test_rejects_translation_that_exceeds_joint_change_limit(self):
        current = tuple(
            math.radians(angle)
            for angle in (0.0, -68.99, 33.74, -4.34, 3.67, 0.02)
        )
        current_xyz = forward_kinematics_xyz(current)
        target = (current_xyz[0] + 150.0, current_xyz[1], current_xyz[2])

        with self.assertRaises(JointMotionLimitError):
            inverse_kinematics_xyz(target, current)

    def test_preview_can_return_solution_that_exceeds_joint_change_limit(self):
        current = tuple(
            math.radians(angle)
            for angle in (0.0, -68.99, 33.74, -4.34, 3.67, 0.02)
        )
        current_xyz = forward_kinematics_xyz(current)
        target = (current_xyz[0] + 30.0, current_xyz[1], current_xyz[2])

        solved = inverse_kinematics_xyz(
            target,
            current,
            max_joint_change_degrees=5.0,
            enforce_joint_change_limit=False,
        )

        self.assertLess(math.dist(forward_kinematics_xyz(solved), target), 0.25)
        largest_joint_change = max(
            abs(math.degrees(solved[index] - current[index]))
            for index in range(6)
        )
        self.assertGreater(largest_joint_change, 5.0)

    def test_rejects_non_finite_target(self):
        with self.assertRaises(ValueError):
            inverse_kinematics_xyz((math.inf, 0.0, 0.0), (0.0,) * 6)

    def test_rejects_unreachable_target(self):
        with self.assertRaises(UnreachableTargetError):
            inverse_kinematics_xyz((10000.0, 10000.0, 10000.0), (0.0,) * 6)

    def test_pose_ik_enforces_selected_approach_and_position(self):
        current = tuple(
            math.radians(angle)
            for angle in (0.0, -68.99, 33.74, -4.34, 3.67, 0.02)
        )
        target_xyz = forward_kinematics_xyz(current)
        for approach in ("left", "right", "front", "back", "top", "bottom"):
            with self.subTest(approach=approach):
                target_rotation = grasp_orientation(approach)
                solved = inverse_kinematics_pose(
                    target_xyz,
                    target_rotation,
                    current,
                    max_joint_change_degrees=360,
                )
                transform = forward_kinematics(solved)
                actual_rotation = tuple(
                    tuple(transform[row][col] for col in range(3))
                    for row in range(3)
                )

                self.assertLess(
                    math.dist(
                        tuple(transform[row][3] for row in range(3)),
                        target_xyz,
                    ),
                    0.25,
                )
                self.assertLess(
                    math.dist(
                        (value for row in actual_rotation for value in row),
                        (value for row in target_rotation for value in row),
                    ),
                    0.02,
                )

    def test_grasp_orientation_rejects_unknown_mode(self):
        with self.assertRaises(ValueError):
            grasp_orientation("diagonal")

    def test_tool_direction_is_normalized_and_uses_a_canonical_roll(self):
        rotation = tool_rotation_from_direction((0.5, 0.5, 0.0))
        direction = tuple(rotation[row][2] for row in range(3))
        expected = math.sqrt(0.5)

        self.assertAlmostEqual(direction[0], expected)
        self.assertAlmostEqual(direction[1], expected)
        self.assertAlmostEqual(direction[2], 0.0)
        for row in range(3):
            self.assertAlmostEqual(
                sum(rotation[row][column] ** 2 for column in range(3)),
                1.0,
            )
        self.assertAlmostEqual(
            sum(rotation[0][column] * rotation[1][column] for column in range(3)),
            0.0,
        )

    def test_tool_direction_rejects_zero_and_non_finite_vectors(self):
        for direction in ((0.0, 0.0, 0.0), (math.inf, 0.0, 1.0)):
            with self.subTest(direction=direction):
                with self.assertRaises(ValueError):
                    tool_rotation_from_direction(direction)

    def test_tool_roll_rotates_about_the_selected_direction(self):
        zero_roll = tool_rotation_from_direction((0.0, 0.0, 1.0))
        quarter_turn = tool_rotation_from_direction((0.0, 0.0, 1.0), 90.0)

        for row in range(3):
            self.assertAlmostEqual(quarter_turn[row][0], zero_roll[row][1])
            self.assertAlmostEqual(quarter_turn[row][1], -zero_roll[row][0])
            self.assertAlmostEqual(quarter_turn[row][2], zero_roll[row][2])
        self.assertEqual(
            tool_rotation_from_direction((0.0, 0.0, 1.0), 360.0),
            zero_roll,
        )
        with self.assertRaises(ValueError):
            tool_rotation_from_direction((0.0, 0.0, 1.0), math.inf)


if __name__ == "__main__":
    unittest.main()
