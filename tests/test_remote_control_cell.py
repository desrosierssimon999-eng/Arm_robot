import re
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from robot_arm.config import RobotConfig
from robot_arm.runtime import create_simulated_runtime
from robot_arm.web.app import create_app


class RobotWebTests(unittest.TestCase):
    def setUp(self):
        self.temporary_directory = TemporaryDirectory()
        config = RobotConfig(
            mode="simulation",
            calibration_path=Path(self.temporary_directory.name) / "calibration.json",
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
        tools = page.index("Tool controls (X, Y, Z)")
        motors = page.index("Single motor controls")
        visualizer = page.index("DH Robot Model &amp; Target Point")
        self.assertLess(calibration, tools)
        self.assertLess(tools, motors)
        self.assertLess(motors, visualizer)
        self.assertIn('aria-label="Claw controls"', page)

        styles = self.client.get("/static/style.css").get_data(as_text=True)
        self.assertIn("grid-template-columns: repeat(3, minmax(0, 1fr))", styles)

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
