import math
import unittest

from arm_kinematics import (
    JointMotionLimitError,
    UnreachableTargetError,
    forward_kinematics,
    forward_kinematics_points,
    inverse_kinematics_xyz,
)


class ArmKinematicsTests(unittest.TestCase):
    def test_forward_kinematics_uses_craig_modified_dh_reference_pose(self):
        points = forward_kinematics_points((0.0,) * 6)
        expected_points = (
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 287.87),
            (20.174, 0.0, 287.87),
            (20.174, 0.0, 548.856),
            (20.174, 260.753, 568.075),
            (20.174, 260.753, 568.075),
            (20.174, 335.498, 568.075),
        )

        self.assertEqual(len(points), len(expected_points))
        for actual, expected in zip(points, expected_points):
            for actual_coordinate, expected_coordinate in zip(actual, expected):
                self.assertAlmostEqual(actual_coordinate, expected_coordinate)

    def test_forward_kinematics_points_include_base_and_end_effector(self):
        points = forward_kinematics_points((0.0,) * 6)

        self.assertEqual(len(points), 7)
        self.assertEqual(points[0], (0.0, 0.0, 0.0))
        self.assertAlmostEqual(points[1][2], 287.87)
        self.assertAlmostEqual(points[2][0], 20.174)
        self.assertAlmostEqual(points[3][2], 548.856)
        self.assertAlmostEqual(points[4][1], 260.753)
        self.assertEqual(points[-1], forward_kinematics((0.0,) * 6))

    def test_inverse_translation_shares_motion_and_limits_joint_changes(self):
        current = tuple(
            math.radians(angle)
            for angle in (0.0, -68.99, 33.74, -4.34, 3.67, 0.02)
        )
        current_xyz = forward_kinematics(current)
        target = (current_xyz[0] + 5.0, current_xyz[1], current_xyz[2])

        solved = inverse_kinematics_xyz(target, current)

        self.assertLess(math.dist(forward_kinematics(solved), target), 0.25)
        changes_degrees = tuple(
            abs(math.degrees(solved[index] - current[index])) for index in range(6)
        )
        self.assertLessEqual(max(changes_degrees), 5.0)
        self.assertGreater(changes_degrees[4], 1.0)

    def test_inverse_translation_reverses_without_large_joint_drift(self):
        current = tuple(
            math.radians(angle)
            for angle in (0.0, -68.99, 33.74, -4.34, 3.67, 0.02)
        )
        original_xyz = forward_kinematics(current)
        forward_target = (original_xyz[0] + 5.0, original_xyz[1], original_xyz[2])
        forward_solution = inverse_kinematics_xyz(forward_target, current)

        returned = inverse_kinematics_xyz(original_xyz, forward_solution)

        self.assertLess(math.dist(forward_kinematics(returned), original_xyz), 0.25)
        largest_joint_drift = max(
            abs(math.degrees(returned[index] - current[index])) for index in range(6)
        )
        self.assertLess(largest_joint_drift, 0.25)

    def test_rejects_translation_that_exceeds_joint_change_limit(self):
        current = tuple(
            math.radians(angle)
            for angle in (0.0, -68.99, 33.74, -4.34, 3.67, 0.02)
        )
        current_xyz = forward_kinematics(current)
        target = (current_xyz[0] + 10.0, current_xyz[1], current_xyz[2])

        with self.assertRaises(JointMotionLimitError):
            inverse_kinematics_xyz(target, current)

    def test_preview_can_return_solution_that_exceeds_joint_change_limit(self):
        current = tuple(
            math.radians(angle)
            for angle in (0.0, -68.99, 33.74, -4.34, 3.67, 0.02)
        )
        current_xyz = forward_kinematics(current)
        target = (current_xyz[0] + 10.0, current_xyz[1], current_xyz[2])

        solved = inverse_kinematics_xyz(
            target,
            current,
            max_joint_change_degrees=5.0,
            enforce_joint_change_limit=False,
        )

        self.assertLess(math.dist(forward_kinematics(solved), target), 0.25)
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


if __name__ == "__main__":
    unittest.main()
