import asyncio
import math
import unittest
from concurrent.futures import Future
from unittest.mock import AsyncMock, Mock, patch

import remote_control_cell


class CartesianPreviewTests(unittest.TestCase):
    def setUp(self):
        zero_offsets = patch.object(
            remote_control_cell, "JOINT_ZERO_OFFSETS_DEGREES", (0.0,) * 6
        )
        zero_offsets.start()
        self.addCleanup(zero_offsets.stop)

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
        self.assertEqual(
            result["motor_direction_signs"],
            list(remote_control_cell.MOTOR_DIRECTION_SIGNS),
        )
        self.assertEqual(
            result["joint_gear_ratios"],
            list(remote_control_cell.JOINT_GEAR_RATIOS),
        )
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
        expected_motor_rotations = tuple(
            target - current
            for target, current in zip(
                remote_control_cell.motor_positions_for_joint_angles(
                    result["predicted_joint_degrees"]
                ),
                motor_positions,
            )
        )
        self.assertEqual(len(result["motor_rotation_changes"]), 6)
        for actual, expected in zip(
            result["motor_rotation_changes"], expected_motor_rotations
        ):
            self.assertAlmostEqual(actual, expected)
        self.assertAlmostEqual(result["target_xyz"][0] - result["current_xyz"][0], 5.0)
        self.assertAlmostEqual(result["target_xyz"][1], result["current_xyz"][1])
        self.assertAlmostEqual(result["target_xyz"][2], result["current_xyz"][2])
        self.assertLess(
            math.dist(result["predicted_points"][-1], result["target_xyz"]),
            0.25,
        )
        for motor in motors:
            motor.move_to_position_abs_user.assert_not_called()

    def test_preview_returns_over_limit_candidate_and_warning_details(self):
        current_joint_degrees = (0.0, -68.99, 33.74, -4.34, 3.67, 0.02)
        motor_positions = remote_control_cell.motor_positions_for_joint_angles(
            current_joint_degrees
        )
        motors = tuple(Mock() for _ in range(6))
        target_joint_degrees = list(current_joint_degrees)
        target_joint_degrees[2] -= 30.58
        target_joint_radians = tuple(
            math.radians(angle) for angle in target_joint_degrees
        )
        target_motor_positions = remote_control_cell.motor_positions_for_joint_angles(
            target_joint_degrees
        )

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
            patch.object(
                remote_control_cell,
                "calculate_cartesian_target",
                return_value=(
                    target_joint_radians,
                    target_motor_positions,
                    remote_control_cell.forward_kinematics_points(
                        target_joint_radians
                    ),
                ),
            ) as calculate_target,
        ):
            response = remote_control_cell.app.test_client().post(
                "/cartesian-preview?dx=5&dy=0&dz=0"
            )

        self.assertEqual(response.status_code, 200)
        result = response.get_json()
        self.assertEqual(
            result["joint_limit_violations"],
            [{"joint": 3, "delta_degrees": -30.58, "limit_degrees": 30}],
        )
        self.assertEqual(len(result["motor_rotation_changes"]), 6)
        calculate_target.assert_called_once()
        self.assertFalse(calculate_target.call_args.kwargs["enforce_joint_change_limit"])
        for motor in motors:
            motor.move_to_position_abs_user.assert_not_called()


class CartesianJogIncrementTests(unittest.TestCase):
    def test_jog_uses_requested_axis_and_increment_without_moving_in_test(self):
        motors = tuple(Mock() for _ in range(6))
        scheduled_coroutines = []

        def schedule_coroutine(coroutine, _loop):
            coroutine.close()
            future = Future()
            result = (
                (1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
                if not scheduled_coroutines
                else None
            )
            future.set_result(result)
            scheduled_coroutines.append(coroutine)
            return future

        with (
            patch.dict(
                remote_control_cell.cartesian_increments_mm,
                {"x": 10, "y": 10, "z": 10},
            ),
            patch.multiple(
                remote_control_cell,
                motor1=motors[0],
                motor2=motors[1],
                motor3=motors[2],
                motor4=motors[3],
                motor5=motors[4],
                motor6=motors[5],
                motor_loop=object(),
                MOTOR_DIRECTION_SIGNS=(1,) * 6,
                JOINT_ZERO_OFFSETS_DEGREES=(0.0,) * 6,
            ),
            patch.object(
                remote_control_cell.asyncio,
                "run_coroutine_threadsafe",
                side_effect=schedule_coroutine,
            ),
            patch.object(
                remote_control_cell,
                "joint_angles_from_motor_positions",
                return_value=(0.0,) * 6,
            ),
            patch.object(
                remote_control_cell,
                "forward_kinematics",
                return_value=(10.0, 20.0, 30.0),
            ),
            patch.object(
                remote_control_cell,
                "calculate_cartesian_target",
                return_value=((0.0,) * 6, (1.0,) * 6, ()),
            ) as calculate_target,
        ):
            response = remote_control_cell.app.test_client().post(
                "/cartesian-jog?axis=x&direction=-1&step_mm=37"
            )

        self.assertEqual(response.status_code, 200)
        self.assertIn("X by -37 mm", response.get_data(as_text=True))
        self.assertEqual(
            calculate_target.call_args.args[1],
            [-27.0, 20.0, 30.0],
        )
        self.assertEqual(len(scheduled_coroutines), 2)
        for motor in motors:
            motor.move_to_position_abs_user.assert_not_called()

    def test_jog_rejects_steps_outside_one_to_two_hundred_mm(self):
        client = remote_control_cell.app.test_client()

        for step in ("0", "201", "1.5", "invalid"):
            with self.subTest(step=step):
                response = client.post(
                    f"/cartesian-jog?axis=x&direction=1&step_mm={step}"
                )
                self.assertEqual(response.status_code, 400)

    def test_increment_setting_is_axis_specific_and_survives_page_refresh(self):
        client = remote_control_cell.app.test_client()
        with patch.dict(
            remote_control_cell.cartesian_increments_mm,
            {"x": 10, "y": 10, "z": 10},
        ):
            response = client.post("/cartesian-increment?axis=y&value=125")
            page = client.get("/").get_data(as_text=True)

        self.assertEqual(response.status_code, 200)
        self.assertIn('id="cartesian-step-y" type="range" min="1" max="200" step="1" value="125"', page)
        self.assertIn('id="cartesian-step-plus-y">125</span>', page)
        self.assertIn('id="cartesian-step-x" type="range" min="1" max="200" step="1" value="10"', page)

    def test_increment_setting_rejects_values_outside_supported_range(self):
        client = remote_control_cell.app.test_client()
        for value in ("0", "201", "1.5", "invalid"):
            with self.subTest(value=value):
                response = client.post(
                    f"/cartesian-increment?axis=x&value={value}"
                )
                self.assertEqual(response.status_code, 400)


class WristJointMappingTests(unittest.TestCase):
    def test_joint_motor_conversions_keep_swapped_wrist_order_inverses(self):
        joint_angles = (0.0, 0.0, 0.0, 0.0, 3.0, 7.0)
        with (
            patch.object(remote_control_cell, "MOTOR_DIRECTION_SIGNS", (1,) * 6),
            patch.object(remote_control_cell, "JOINT_ZERO_OFFSETS_DEGREES", (0,) * 6),
        ):
            motor_positions = remote_control_cell.motor_positions_for_joint_angles(
                joint_angles
            )
            converted_angles = (
                remote_control_cell.joint_angles_from_motor_positions(motor_positions)
            )

        self.assertAlmostEqual(motor_positions[4], 10.0 * 67.82)
        self.assertAlmostEqual(motor_positions[5], 4.0 * 67.82)
        for actual, expected in zip(converted_angles, joint_angles):
            self.assertAlmostEqual(actual, expected)

    def test_wrist_manual_routes_use_the_swapped_motor_pair_directions(self):
        client = remote_control_cell.app.test_client()
        with patch.object(
            remote_control_cell,
            "run_joint_move",
            return_value=("Moved", 200),
        ) as move_joint:
            response = client.get("/rot_clockwise2")
            self.assertEqual(response.status_code, 200)
            step5 = remote_control_cell.increments["motor5"]
            move_joint.assert_called_once_with(
                "Angle 5 clockwise",
                step5,
                -step5,
                remote_control_cell.speed_percent["motor5"],
            )

            move_joint.reset_mock()
            response = client.get("/rot_clockwise3")
            self.assertEqual(response.status_code, 200)
            step6 = remote_control_cell.increments["motor6"]
            move_joint.assert_called_once_with(
                "Angle 6 clockwise",
                step6,
                step6,
                remote_control_cell.speed_percent["motor6"],
            )


class ZeroPoseCalibrationTests(unittest.TestCase):
    def test_capture_zero_reads_encoders_and_applies_offsets_without_moving(self):
        signs = (1, 1, 1, -1, 1, -1)
        gear_ratios = (13.5, 150.0, 150.0, 48.0, 67.82, 67.82)
        raw_joint_angles = (10.0, -5.0, 2.0, 7.0, 3.0, -4.0)
        motor_positions = (
            raw_joint_angles[0] * gear_ratios[0] / signs[0],
            raw_joint_angles[1] * gear_ratios[1] / signs[1],
            raw_joint_angles[2] * gear_ratios[2] / signs[2],
            raw_joint_angles[3] * gear_ratios[3] / signs[3],
            (raw_joint_angles[4] + raw_joint_angles[5])
            * gear_ratios[4]
            / signs[4],
            (raw_joint_angles[5] - raw_joint_angles[4])
            * gear_ratios[5]
            / signs[5],
        )
        motors = tuple(AsyncMock() for _ in range(6))
        for motor, position in zip(motors, motor_positions):
            motor.get_current_position_user.return_value = position

        def run_coroutine(coroutine, _loop):
            future = Future()
            try:
                future.set_result(asyncio.run(coroutine))
            except Exception as error:
                future.set_exception(error)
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
                MOTOR_DIRECTION_SIGNS=signs,
                JOINT_GEAR_RATIOS=gear_ratios,
                JOINT_ZERO_OFFSETS_DEGREES=None,
            ),
            patch.object(
                remote_control_cell.asyncio,
                "run_coroutine_threadsafe",
                side_effect=run_coroutine,
            ),
        ):
            client = remote_control_cell.app.test_client()
            uncalibrated = client.get("/robot-state")
            response = client.post("/calibrate-zero")
            live_pose = client.get("/robot-state")

        self.assertEqual(uncalibrated.status_code, 409)
        self.assertEqual(response.status_code, 200)
        self.assertEqual(live_pose.status_code, 200)
        result = response.get_json()
        live_result = live_pose.get_json()
        for actual, expected in zip(
            result["zero_offsets_degrees"], (-angle for angle in raw_joint_angles)
        ):
            self.assertAlmostEqual(actual, expected)
        for angle in result["joint_degrees"]:
            self.assertAlmostEqual(angle, 0.0)
        self.assertEqual(
            len(result["points"]),
            7,
        )
        for angle in live_result["joint_degrees"]:
            self.assertAlmostEqual(angle, 0.0)
        for motor in motors:
            self.assertEqual(motor.get_current_position_user.await_count, 2)
            motor.move_to_position_abs_user.assert_not_awaited()


class CalculationDetailsMarkupTests(unittest.TestCase):
    def test_control_panel_orders_tool_controls_motors_then_visualizer(self):
        response = remote_control_cell.app.test_client().get("/")

        self.assertEqual(response.status_code, 200)
        page = response.get_data(as_text=True)
        calibration_index = page.index("Capture DH zero")
        tool_controls_index = page.index("Tool controls (X, Y, Z)")
        motor_controls_index = page.index("Single motor controls")
        visualizer_index = page.index("DH Robot Model &amp; Target Point")
        self.assertLess(calibration_index, motor_controls_index)
        self.assertLess(tool_controls_index, motor_controls_index)
        self.assertLess(motor_controls_index, visualizer_index)
        self.assertIn("grid-template-columns: repeat(3, minmax(0, 1fr))", page)
        self.assertIn('aria-label="Claw controls"', page)

    def test_cartesian_jog_has_independent_one_to_two_hundred_mm_sliders(self):
        with patch.dict(
            remote_control_cell.cartesian_increments_mm,
            {"x": 10, "y": 10, "z": 10},
        ):
            response = remote_control_cell.app.test_client().get("/")

        self.assertEqual(response.status_code, 200)
        page = response.get_data(as_text=True)
        for axis in ("x", "y", "z"):
            with self.subTest(axis=axis):
                self.assertIn(
                    f'id="cartesian-step-{axis}" type="range" min="1" '
                    'max="200" step="1" value="10"',
                    page,
                )
                self.assertIn(f"updateCartesianStepLabel('{axis}', this.value)", page)
                self.assertIn(f"setCartesianIncrement('{axis}', this.value)", page)
        self.assertIn("step_mm: step", page)

    def test_zero_calibration_control_explains_manual_alignment(self):
        response = remote_control_cell.app.test_client().get("/")

        self.assertEqual(response.status_code, 200)
        page = response.get_data(as_text=True)
        self.assertIn("Capture DH zero", page)
        self.assertIn("Align the arm to DH zero", page)
        self.assertIn("will not move the motors", page)
        self.assertIn("Capture again after each app restart", page)

    def test_isometric_view_has_rotation_and_reset_controls(self):
        response = remote_control_cell.app.test_client().get("/")

        self.assertEqual(response.status_code, 200)
        page = response.get_data(as_text=True)
        self.assertIn('id="view-3d"', page)
        self.assertIn('id="reset-3d-view"', page)
        self.assertIn("Rotatable 3D view of the robot", page)
        self.assertIn("pointermove", page)
        self.assertIn("ArrowLeft", page)

    def test_collapsible_math_section_renders_below_dh_table(self):
        response = remote_control_cell.app.test_client().get("/")

        self.assertEqual(response.status_code, 200)
        page = response.get_data(as_text=True)
        table_index = page.index('id="segment-details-body"')
        details_index = page.index('<details class="calculation-details">')
        target_form_index = page.index('id="target-form"')
        self.assertLess(table_index, details_index)
        self.assertLess(details_index, target_form_index)
        self.assertIn("Calculation formulas and numeric substitutions", page)

    def test_rendered_script_keeps_newline_escapes_inside_string_literals(self):
        response = remote_control_cell.app.test_client().get("/")

        self.assertEqual(response.status_code, 200)
        page = response.get_data(as_text=True)
        self.assertNotIn(".join('\n')", page)


if __name__ == "__main__":
    unittest.main()
