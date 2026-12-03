import math
import re
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from robot_arm.config import RobotConfig
from robot_arm.kinematics import forward_kinematics
from robot_arm.runtime import create_simulated_runtime
from robot_arm.web.app import create_app


class RobotWebTests(unittest.TestCase):
    def setUp(self):
        self.temporary_directory = TemporaryDirectory()
        config = RobotConfig(
            mode="simulation",
            calibration_path=Path(self.temporary_directory.name) / "calibration.json",
            saved_motor_positions_path=(
                Path(self.temporary_directory.name) / "saved_motor_positions.json"
            ),
        )
        self.runtime = create_simulated_runtime(config)
        self.app = create_app(self.runtime)
        self.app.config["TESTING"] = True
        self.client = self.app.test_client()
        page = self.client.get("/")
        self.assertEqual(page.status_code, 200)
        match = re.search(
            r'<meta name="csrf-token" content="([^"]+)"', page.get_data(as_text=True)
        )
        self.assertIsNotNone(match)
        self.csrf_headers = {"X-CSRF-Token": match.group(1)}

    def tearDown(self):
        self.runtime.close()
        self.temporary_directory.cleanup()

    def test_control_panel_order_and_compact_motor_grid(self):
        page = self.client.get("/").get_data(as_text=True)
        calibration = page.index("DH Zero Calibration")
        sequence = page.index("<h2>Gripper approach sequence</h2>")
        approach = page.index("<h2>Gripper approach</h2>")
        tools = page.index("Tool controls (X, Y, Z)")
        motors = page.index("Single motor controls")
        positions = page.index("Motor positions")
        visualizer = page.index("DH Robot Model &amp; Target Point")
        self.assertLess(calibration, tools)
        self.assertLess(sequence, approach)
        self.assertLess(approach, tools)
        self.assertLess(tools, motors)
        self.assertLess(motors, positions)
        self.assertLess(positions, visualizer)
        self.assertIn('aria-label="Claw controls"', page)
        self.assertIn('aria-label="Live motor positions"', page)
        self.assertIn('id="save-motor-position-button"', page)
        self.assertIn('id="set-saved-motor-position"', page)
        self.assertIn('id="motor-units-6"', page)
        self.assertIn('id="motor-degrees-7"', page)
        for field in (
            "approach-offset-x",
            "approach-offset-y",
            "approach-offset-z",
            "approach-direction-x",
            "approach-direction-y",
            "approach-direction-z",
            "approach-roll-degrees",
        ):
            self.assertIn(f'id="{field}"', page)
        self.assertIn("Direction values are normalized automatically", page)
        self.assertIn('id="add-approach-command"', page)
        self.assertIn('id="run-approach-sequence"', page)
        self.assertIn('id="approach-sequence-status"', page)
        self.assertIn('data-add-command="arm"', page)
        self.assertIn('data-add-command="close-gripper"', page)
        self.assertIn("Queue up to 10 commands", page)

        styles = self.client.get("/static/style.css").get_data(as_text=True)
        self.assertIn("grid-template-columns: repeat(3, minmax(0, 1fr))", styles)

    def test_gripper_close_action_is_available_for_sequences(self):
        angle_before = self.runtime.gripper.angle

        response = self.client.post(
            "/api/v1/gripper/close",
            json={"additional_degrees": 10},
            headers=self.csrf_headers,
        )

        self.assertEqual(response.status_code, 200, response.get_json())
        self.assertEqual(self.runtime.gripper.angle, angle_before - 60)

    def test_gripper_additional_close_movement_is_limited_to_ten_degrees(self):
        response = self.client.post(
            "/api/v1/gripper/close",
            json={"additional_degrees": 11},
            headers=self.csrf_headers,
        )

        self.assertEqual(response.status_code, 400)
        self.assertEqual(self.runtime.gripper.angle, 90.0)

    def test_motor_position_panel_reads_positions_without_calibration(self):
        response = self.client.get("/motor-positions")
        self.assertEqual(response.status_code, 200)
        initial = response.get_json()
        self.assertEqual(initial["motor_positions_units"], [0.0] * 6)
        self.assertEqual(initial["motor_equivalent_degrees"], [0.0] * 6)
        self.assertEqual(initial["gripper_commanded_degrees"], 90.0)

        moved = self.client.post("/forward", headers=self.csrf_headers)
        self.assertEqual(moved.status_code, 200)
        updated = self.client.get("/motor-positions").get_json()
        self.assertEqual(updated["motor_positions_units"][0], 200.0)
        self.assertAlmostEqual(
            updated["motor_equivalent_degrees"][0],
            200 / self.runtime.config.joint_gear_ratios[0],
        )

    def test_saved_motor_position_can_be_restored_with_explicit_confirmation(self):
        empty_status = self.client.get("/saved-motor-position")
        self.assertEqual(empty_status.status_code, 200)
        self.assertFalse(empty_status.get_json()["available"])

        rejected = self.client.post(
            "/set-saved-motor-position",
            json={"operator_confirmed": False},
            headers=self.csrf_headers,
        )
        self.assertEqual(rejected.status_code, 400)

        saved = self.client.post(
            "/save-motor-position",
            headers=self.csrf_headers,
        )
        self.assertEqual(saved.status_code, 200)
        self.assertEqual(saved.get_json()["motor_positions_units"], [0.0] * 6)

        moved = self.client.post("/forward", headers=self.csrf_headers)
        self.assertEqual(moved.status_code, 200)
        before_restore = self.client.get("/motor-positions").get_json()
        self.assertEqual(before_restore["motor_positions_units"][0], 200.0)

        restored = self.client.post(
            "/set-saved-motor-position",
            json={"operator_confirmed": True},
            headers=self.csrf_headers,
        )
        self.assertEqual(restored.status_code, 200)
        final_positions = self.client.get("/motor-positions").get_json()
        self.assertEqual(final_positions["motor_positions_units"], [0.0] * 6)

    def test_xyz_increment_controls_keep_independent_values_after_refresh(self):
        response = self.client.post(
            "/cartesian-increment?axis=y&value=125",
            headers=self.csrf_headers,
        )
        self.assertEqual(response.status_code, 200)
        page = self.client.get("/").get_data(as_text=True)
        self.assertIn(
            'id="cartesian-step-y" type="range" min="1" max="200" step="1" value="125"',
            page,
        )
        self.assertIn('id="cartesian-step-plus-y">125</span>', page)
        self.assertIn(
            'id="cartesian-step-x" type="range" min="1" max="200" step="1" value="10"',
            page,
        )

    def test_motor_degree_sliders_match_unit_increments_by_gear_ratio(self):
        response = self.client.post(
            "/increment?motor=1&value=150",
            headers=self.csrf_headers,
        )
        self.assertEqual(response.status_code, 200)

        page = self.client.get("/").get_data(as_text=True)
        self.assertIn(
            'id="increment-1" type="range" min="10" max="1215" step="1" value="150"',
            page,
        )
        self.assertIn(
            'id="degree-value-1">11.11°</output>',
            page,
        )
        self.assertIn(
            'id="degree-1" type="range" min="0.7407407407" max="90" step="any" '
            'value="11.1111111111" data-gear-ratio="13.5"',
            page,
        )
        for motor_id in range(1, 7):
            with self.subTest(motor_id=motor_id):
                self.assertRegex(
                    page,
                    rf'id="degree-{motor_id}" type="range"[^>]*max="90"',
                )
                self.assertRegex(
                    page,
                    rf'id="degree-number-{motor_id}" type="number"[^>]*max="90"',
                )
        self.assertIn(
            'id="degree-number-1" type="number" min="0.7407407407" max="90"',
            page,
        )

        maximum_increment = 1215
        response = self.client.post(
            f"/increment?motor=1&value={maximum_increment}",
            headers=self.csrf_headers,
        )
        self.assertEqual(response.status_code, 200)
        page = self.client.get("/").get_data(as_text=True)
        self.assertIn('id="degree-value-1">90.00°</output>', page)
        self.assertIn(
            'id="degree-number-1" type="number" min="0.7407407407" '
            'max="90" step="any" value="90.00"',
            page,
        )

    def test_all_arm_motors_accept_increments_through_90_degrees(self):
        for motor_id, gear_ratio in enumerate(
            self.runtime.config.joint_gear_ratios,
            start=1,
        ):
            maximum_increment = math.ceil(90 * gear_ratio)
            with self.subTest(motor_id=motor_id):
                response = self.client.post(
                    f"/increment?motor={motor_id}&value={maximum_increment}",
                    headers=self.csrf_headers,
                )
                self.assertEqual(response.status_code, 200)

        response = self.client.post(
            "/increment?motor=1&value=1216",
            headers=self.csrf_headers,
        )
        self.assertEqual(response.status_code, 400)

    def test_legacy_action_paths_reject_get_and_require_csrf_for_post(self):
        for path in ("/forward", "/stop", "/calibrate-zero"):
            with self.subTest(path=path):
                self.assertEqual(self.client.get(path).status_code, 405)
        self.assertEqual(self.client.post("/forward").status_code, 403)
        moved = self.client.post("/forward", headers=self.csrf_headers)
        self.assertEqual(moved.status_code, 200)
        self.assertEqual(moved.get_json()["command"], "forward")

    def test_software_stop_is_latched_and_requires_explicit_reset(self):
        stopped = self.client.post("/stop", headers=self.csrf_headers)
        self.assertEqual(stopped.status_code, 200)
        self.assertFalse(stopped.get_json()["hardware_estop_installed"])
        rejected = self.client.post("/forward", headers=self.csrf_headers)
        self.assertEqual(rejected.status_code, 409)

        missing_confirmation = self.client.post(
            "/api/v1/safety/reset",
            json={"operator_confirmed": False},
            headers=self.csrf_headers,
        )
        self.assertEqual(missing_confirmation.status_code, 400)
        reset = self.client.post(
            "/api/v1/safety/reset",
            json={"operator_confirmed": True},
            headers=self.csrf_headers,
        )
        self.assertEqual(reset.status_code, 200)
        self.assertEqual(
            self.client.post("/forward", headers=self.csrf_headers).status_code,
            200,
        )

    def test_invalid_steps_are_rejected_without_float_or_boolean_coercion(self):
        for step in ("0", "201", "1.5", "invalid"):
            with self.subTest(step=step):
                response = self.client.post(
                    f"/cartesian-jog?axis=x&direction=1&step_mm={step}",
                    headers=self.csrf_headers,
                )
                self.assertEqual(response.status_code, 400)

        boolean_increment = self.client.post(
            "/api/v1/cartesian/increment",
            json={"axis": "x", "value": True},
            headers=self.csrf_headers,
        )
        self.assertEqual(boolean_increment.status_code, 400)

        invalid_orientation = self.client.post(
            "/api/v1/cartesian/approach/preview",
            json={"orientation": "diagonal"},
            headers=self.csrf_headers,
        )
        self.assertEqual(invalid_orientation.status_code, 400)
        invalid_direction = self.client.post(
            "/api/v1/cartesian/approach/preview",
            json={"offset": [0, 0, 0], "direction": [0, 0, 0]},
            headers=self.csrf_headers,
        )
        self.assertEqual(invalid_direction.status_code, 400)
        invalid_roll = self.client.post(
            "/api/v1/cartesian/approach/preview",
            json={
                "offset": [0, 0, 0],
                "direction": [0, 0, 1],
                "roll_degrees": True,
            },
            headers=self.csrf_headers,
        )
        self.assertEqual(invalid_roll.status_code, 400)

    def test_approach_preview_is_six_axis_and_does_not_move_motors(self):
        calibrated = self.client.post(
            "/calibrate-zero",
            headers=self.csrf_headers,
        )
        self.assertEqual(calibrated.status_code, 200)
        positions_before = self.runtime.submit(
            self.runtime.arm.read_positions(),
            timeout=5,
        )
        xyz_preview = self.client.post(
            "/cartesian-preview?dx=0&dy=0&dz=0",
            headers=self.csrf_headers,
        )
        self.assertEqual(xyz_preview.status_code, 200)
        self.assertNotIn("grasp_orientation", xyz_preview.get_json())

        response = self.client.post(
            "/api/v1/cartesian/approach/preview",
            json={"orientation": "front"},
            headers=self.csrf_headers,
        )

        self.assertEqual(response.status_code, 200)
        self.assertEqual(response.get_json()["grasp_orientation"], "front")
        positions_after = self.runtime.submit(
            self.runtime.arm.read_positions(),
            timeout=5,
        )
        self.assertEqual(positions_after, positions_before)

    def test_gripper_pose_preview_and_apply_combine_offset_and_direction(self):
        calibrated = self.client.post(
            "/calibrate-zero",
            headers=self.csrf_headers,
        )
        self.assertEqual(calibrated.status_code, 200)

        current_transform = forward_kinematics((0.0,) * 6)
        direction = [current_transform[row][2] for row in range(3)]
        offset = [1.0, 2.0, 3.0]
        payload = {"offset": offset, "direction": direction, "roll_degrees": 15}
        positions_before = self.runtime.submit(
            self.runtime.arm.read_positions(),
            timeout=5,
        )

        preview = self.client.post(
            "/api/v1/cartesian/approach/preview",
            json=payload,
            headers=self.csrf_headers,
        )
        self.assertEqual(preview.status_code, 200, preview.get_json())
        preview_data = preview.get_json()
        self.assertEqual(preview_data["tool_roll_degrees"], 15.0)
        for axis in range(3):
            self.assertAlmostEqual(preview_data["tool_direction"][axis], direction[axis])
        for axis in range(3):
            self.assertAlmostEqual(
                preview_data["target_xyz"][axis],
                preview_data["current_xyz"][axis] + offset[axis],
                places=2,
            )
        positions_after_preview = self.runtime.submit(
            self.runtime.arm.read_positions(),
            timeout=5,
        )
        self.assertEqual(positions_after_preview, positions_before)

        applied = self.client.post(
            "/api/v1/cartesian/approach",
            json=payload,
            headers=self.csrf_headers,
        )
        self.assertEqual(applied.status_code, 200, applied.get_json())
        actual = self.client.get("/robot-state").get_json()["xyz"]
        self.assertLess(math.dist(actual, preview_data["target_xyz"]), 0.5)

    def test_example_pose_preview_flags_per_joint_limit_without_moving(self):
        calibrated = self.client.post(
            "/calibrate-zero",
            headers=self.csrf_headers,
        )
        self.assertEqual(calibrated.status_code, 200)
        positions_before = self.runtime.submit(
            self.runtime.arm.read_positions(),
            timeout=5,
        )

        payload = {"offset": [50, 50, 10], "direction": [0, 0, 1]}
        preview = self.client.post(
            "/api/v1/cartesian/approach/preview",
            json=payload,
            headers=self.csrf_headers,
        )
        self.assertEqual(preview.status_code, 200, preview.get_json())
        result = preview.get_json()
        self.assertEqual(result["tool_direction"], [0.0, 0.0, 1.0])
        self.assertEqual(result["tool_roll_degrees"], 0.0)
        for actual, expected in zip(result["target_xyz"], (405.672, 50.0, 578.075)):
            self.assertAlmostEqual(actual, expected, places=2)
        self.assertEqual(
            {item["joint"] for item in result["joint_limit_violations"]},
            {5, 6},
        )

        apply = self.client.post(
            "/api/v1/cartesian/approach",
            json=payload,
            headers=self.csrf_headers,
        )
        self.assertEqual(apply.status_code, 422)
        positions_after = self.runtime.submit(
            self.runtime.arm.read_positions(),
            timeout=5,
        )
        self.assertEqual(positions_after, positions_before)

    def test_calibration_confirmation_is_visible_after_restart(self):
        captured = self.client.post(
            "/calibrate-zero", headers=self.csrf_headers
        )
        self.assertEqual(captured.status_code, 200)
        calibration_path = self.runtime.config.calibration_path
        self.runtime.close()

        config = RobotConfig(
            mode="simulation",
            calibration_path=calibration_path,
        )
        self.runtime = create_simulated_runtime(config)
        self.app = create_app(self.runtime)
        self.client = self.app.test_client()
        page = self.client.get("/").get_data(as_text=True)
        self.assertIn("saved calibration is available but is not active", page)
        self.assertEqual(self.client.get("/robot-state").status_code, 409)
        match = re.search(r'<meta name="csrf-token" content="([^"]+)"', page)
        response = self.client.post(
            "/api/v1/calibration/confirm",
            headers={"X-CSRF-Token": match.group(1)},
        )
        self.assertEqual(response.status_code, 200)
        self.assertEqual(self.client.get("/robot-state").status_code, 200)

    def test_ui_uses_external_assets_and_discloses_software_only_stop(self):
        page = self.client.get("/").get_data(as_text=True)
        self.assertIn('href="/static/style.css"', page)
        self.assertIn('src="/static/app.js"', page)
        self.assertIn("not safety-rated, does not isolate motor power", page)
        self.assertIn("not a hardwired emergency stop", page)
        self.assertIn("No physical E-stop is installed", page)
        self.assertIn(
            "A saved calibration must be confirmed after each app restart",
            page,
        )
        script = self.client.get("/static/app.js").get_data(as_text=True)
        self.assertNotIn("{{", script)
        self.assertIn("'X-CSRF-Token': token", script)


if __name__ == "__main__":
    unittest.main()
