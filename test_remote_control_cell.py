import math
import unittest
from concurrent.futures import Future
from unittest.mock import Mock, patch

import remote_control_cell


class CartesianPreviewTests(unittest.TestCase):
    def test_preview_returns_predicted_pose_without_moving_motors(self):
        current_joint_degrees = (0.0, -68.99, 33.74, -4.34, 3.67, 0.02)
        motor_positions = remote_control_cell.motor_positions_for_joint_angles(
            current_joint_degrees
        )
        motors = tuple(Mock() for _ in range(6))

        def read_positions(coroutine, _loop):
            coroutine.close()
            future = Future()
            future.set_result(motor_positions)
            return future

        with (
            patch.multiple(
                remote_control_cell,
                motor1=motors[0],
                motor2=motors[1],
                motor3=motors[2],
                motor4=motors[3],
                motor5=motors[4],
                motor6=motors[5],
                motor_loop=object(),
            ),
            patch.object(
                remote_control_cell.asyncio,
                "run_coroutine_threadsafe",
                side_effect=read_positions,
            ),
        ):
            response = remote_control_cell.app.test_client().post(
                "/cartesian-preview?dx=5&dy=0&dz=0"
            )

        self.assertEqual(response.status_code, 200)
        result = response.get_json()
        self.assertEqual(len(result["current_points"]), 7)
        self.assertEqual(len(result["predicted_points"]), 7)
        self.assertEqual(len(result["current_joint_degrees"]), 6)
        self.assertEqual(len(result["predicted_joint_degrees"]), 6)
        for actual, expected in zip(
            result["current_joint_degrees"], current_joint_degrees
        ):
            self.assertAlmostEqual(actual, expected)
        for predicted, current, delta in zip(
            result["predicted_joint_degrees"],
            result["current_joint_degrees"],
            result["joint_delta_degrees"],
        ):
            self.assertAlmostEqual(predicted, current + delta)
        self.assertAlmostEqual(result["target_xyz"][0] - result["current_xyz"][0], 5.0)
        self.assertAlmostEqual(result["target_xyz"][1], result["current_xyz"][1])
        self.assertAlmostEqual(result["target_xyz"][2], result["current_xyz"][2])
        self.assertLess(
            math.dist(result["predicted_points"][-1], result["target_xyz"]),
            0.25,
        )
        for motor in motors:
            motor.move_to_position_abs_user.assert_not_called()


if __name__ == "__main__":
    unittest.main()
