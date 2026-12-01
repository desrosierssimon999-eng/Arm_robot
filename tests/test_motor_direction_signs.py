import re
import unittest

import check_motor_directions as direction_test


class JointDirectionTests(unittest.TestCase):
    def setUp(self):
        self.client = direction_test.app.test_client()
        page = self.client.get("/joint-direction-check")
        self.assertEqual(page.status_code, 200)
        match = re.search(
            r'<meta name="csrf-token" content="([^"]+)"',
            page.get_data(as_text=True),
        )
        self.assertIsNotNone(match)
        self.headers = {"X-CSRF-Token": match.group(1)}

    def test_home_page_has_one_positive_step_button_per_joint(self):
        page = self.client.get("/joint-direction-check").get_data(as_text=True)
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
        runtime = direction_test.app.extensions["robot_runtime"]
        before = runtime.submit(runtime.arm.read_positions(), timeout=5)

        response = self.client.post("/test/6", headers=self.headers)

        self.assertEqual(response.status_code, 200)
        result = response.get_json()
        self.assertEqual(result["joint"], 6)
        self.assertEqual(result["step_degrees"], 1.0)
        after = runtime.submit(runtime.arm.read_positions(), timeout=5)
        for index in range(4):
            self.assertEqual(after[index], before[index])
        self.assertAlmostEqual(after[4] - before[4], 67.82)
        self.assertAlmostEqual(after[5] - before[5], 67.82)

    def test_invalid_joint_is_rejected_without_motion(self):
        response = self.client.post("/test/7", headers=self.headers)
        self.assertEqual(response.status_code, 400)
        self.assertEqual(
            response.get_json()["error"],
            "Joint number must be from 1 to 6",
        )


if __name__ == "__main__":
    unittest.main()
