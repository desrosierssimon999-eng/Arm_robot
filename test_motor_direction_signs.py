import asyncio
import unittest
from concurrent.futures import Future
from unittest.mock import AsyncMock, patch

import remote_control_cell as controller
import check_motor_directions as direction_test


class JointDirectionTests(unittest.TestCase):
    def test_home_page_has_one_positive_step_button_per_joint(self):
        response = direction_test.app.test_client().get("/")

        self.assertEqual(response.status_code, 200)
        page = response.get_data(as_text=True)
        self.assertEqual(page.count('data-axis="'), 6)
        self.assertEqual(page.count("Test +1°"), 6)

    def test_wrist_steps_use_differential_motor_directions(self):
        joint_five = direction_test.joint_motor_deltas(5)
        joint_six = direction_test.joint_motor_deltas(6)

        self.assertEqual(joint_five[:4], (0.0, 0.0, 0.0, 0.0))
        self.assertEqual(joint_five[4:], (67.82, -67.82))
        self.assertEqual(joint_six[:4], (0.0, 0.0, 0.0, 0.0))
        self.assertEqual(joint_six[4:], (67.82, 67.82))

    def test_post_moves_only_the_selected_differential_pair(self):
        motors = [AsyncMock() for _ in range(6)]
        for motor in motors:
            motor.get_current_position_user.return_value = 100.0
        patches = patch.multiple(
            controller,
            **{f"motor{index + 1}": motor for index, motor in enumerate(motors)},
            motor_loop=object(),
        )
        patches.start()
        self.addCleanup(patches.stop)

        def run_coroutine(coroutine, _):
            future = Future()
            try:
                future.set_result(asyncio.run(coroutine))
            except Exception as error:
                future.set_exception(error)
            return future

        with patch.object(
            direction_test.asyncio,
            "run_coroutine_threadsafe",
            side_effect=run_coroutine,
        ):
            response = direction_test.app.test_client().post("/test/6")

        self.assertEqual(response.status_code, 200)
        for motor in motors[:4]:
            motor.get_current_position_user.assert_not_awaited()
            motor.move_to_position_abs_user.assert_not_awaited()
        self.assertAlmostEqual(
            motors[4].move_to_position_abs_user.await_args.args[0],
            167.82,
        )
        self.assertAlmostEqual(
            motors[5].move_to_position_abs_user.await_args.args[0],
            167.82,
        )
        self.assertEqual(
            motors[4].move_to_position_abs_user.await_args.kwargs,
            {"speed_user": 135.64, "wait": True},
        )
        self.assertEqual(
            motors[5].move_to_position_abs_user.await_args.kwargs,
            {"speed_user": 135.64, "wait": True},
        )

    def test_invalid_joint_is_rejected_without_motion(self):
        response = direction_test.app.test_client().post("/test/7")
        self.assertEqual(response.status_code, 400)
        self.assertEqual(response.get_json()["error"], "Joint number must be from 1 to 6")


if __name__ == "__main__":
    unittest.main()
