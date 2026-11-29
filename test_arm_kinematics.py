import math
import unittest

from arm_kinematics import (
    UnreachableTargetError,
    forward_kinematics,
    inverse_kinematics_xyz,
)


class ArmKinematicsTests(unittest.TestCase):
    def test_inverse_translation_reaches_target_and_holds_wrist(self):
        current = tuple(
            math.radians(angle) for angle in (10.0, 35.0, -55.0, 20.0, -15.0, 40.0)
        )
        target_angles = list(current)
        target_angles[0] += math.radians(0.5)
        target_angles[1] -= math.radians(0.5)
        target_angles[2] += math.radians(0.5)
        target = forward_kinematics(target_angles)

        solved = inverse_kinematics_xyz(target, current)

        reached = forward_kinematics(solved)
        self.assertLess(math.dist(reached, target), 0.25)
        self.assertEqual(solved[3:], current[3:])

    def test_rejects_non_finite_target(self):
        with self.assertRaises(ValueError):
            inverse_kinematics_xyz((math.inf, 0.0, 0.0), (0.0,) * 6)

    def test_rejects_unreachable_target(self):
        with self.assertRaises(UnreachableTargetError):
            inverse_kinematics_xyz((10000.0, 10000.0, 10000.0), (0.0,) * 6)


if __name__ == "__main__":
    unittest.main()
