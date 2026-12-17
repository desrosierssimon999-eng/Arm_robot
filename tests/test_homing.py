import asyncio
import re

import pytest

from robot_arm.config import HomeScanSettings, RobotConfig
from robot_arm.hardware.home_sensors import RpiGpioHomeSensors
from robot_arm.kinematics.motor_mapping import joint_angles_from_motor_positions
from robot_arm.runtime import create_simulated_runtime
from robot_arm.services.homing import (
    ArmJointAxis,
    HomingError,
    home_joint,
)
from robot_arm.services.motion import SoftwareStopLatchedError
from robot_arm.web.app import create_app


CONFIG = RobotConfig(mode="simulation")


class VirtualArm:
    """Constant-speed motors on a virtual clock, so scans are deterministic."""

    def __init__(self):
        self.positions = [0.0] * 6
        self.speeds = [0.0] * 6
        self.now = 0.0

    def joint_angles(self):
        return joint_angles_from_motor_positions(
            self.positions,
            gear_ratios=CONFIG.joint_gear_ratios,
            direction_signs=CONFIG.motor_direction_signs,
            zero_offsets_degrees=(0.0,) * 6,
        )

    async def sleep(self, seconds):
        for index, speed in enumerate(self.speeds):
            self.positions[index] += speed * seconds
        self.now += seconds

    def monotonic(self):
        return self.now

    async def read_motor_position(self, motor_index):
        return self.positions[motor_index]

    async def set_motor_speed(self, motor_index, speed_user):
        self.speeds[motor_index] = speed_user

    async def stop_motor(self, motor_index):
        self.speeds[motor_index] = 0.0

    async def move_motor_to(self, motor_index, target_position, speed_user):
        self.positions[motor_index] = target_position


def axis_for(arm, joint_index):
    return ArmJointAxis(
        arm, joint_index, CONFIG.joint_gear_ratios, CONFIG.motor_direction_signs
    )


def test_home_configuration_parses_per_joint_values_and_rejects_bad_ones(monkeypatch):
    assert RobotConfig().home_sensor_gpio_pins == (17, None, None, None, None, None)
    monkeypatch.setenv("HOME_SENSOR_GPIO_PINS", "17, 18,,none")
    monkeypatch.setenv("HOME_SCAN_DIRECTIONS", "1,-1")
    config = RobotConfig.from_env()
    assert config.home_sensor_gpio_pins == (17, 18, None, None, None, None)
    assert config.home_scan_directions == (1, -1, 1, 1, 1, 1)
    with pytest.raises(ValueError, match="own home sensor GPIO"):
        RobotConfig(home_sensor_gpio_pins=(17, 17, None, None, None, None))
    with pytest.raises(ValueError, match="BCM pins"):
        RobotConfig(home_sensor_gpio_pins=(28, None, None, None, None, None))
    with pytest.raises(ValueError, match="HOME_SCAN_DIRECTIONS"):
        RobotConfig(home_scan_directions=(1, 1, 1, 1, 1, 0))
    with pytest.raises(ValueError, match="fine_step_degrees"):
        HomeScanSettings(fine_step_degrees=0)


def test_wrist_joints_drive_both_motors_and_leave_the_other_joint_alone():
    arm = VirtualArm()
    for joint_index, other_index in ((4, 5), (5, 4)):
        asyncio.run(axis_for(arm, joint_index).move_to(10.0, 10.0))
        angles = arm.joint_angles()
        assert angles[joint_index] == pytest.approx(10.0)
        assert angles[other_index] == pytest.approx(0.0)
        asyncio.run(axis_for(arm, joint_index).move_to(0.0, 10.0))

    asyncio.run(axis_for(arm, 4).set_speed(5.0))
    assert arm.speeds[4] == pytest.approx(CONFIG.motor_direction_signs[4] * CONFIG.joint_gear_ratios[4] * 5)
    assert arm.speeds[5] == pytest.approx(-CONFIG.motor_direction_signs[5] * CONFIG.joint_gear_ratios[5] * 5)
    assert arm.speeds[:4] == [0.0] * 4
    asyncio.run(axis_for(arm, 4).stop())
    assert arm.speeds == [0.0] * 6


@pytest.mark.parametrize("joint_index", range(6))
@pytest.mark.parametrize("direction", (1, -1))
def test_home_scan_centers_each_joint_on_its_own_sensor(joint_index, direction):
    arm = VirtualArm()
    low, high = sorted((direction * 5.0, direction * 7.0))
    result = asyncio.run(home_joint(
        axis_for(arm, joint_index),
        lambda: low <= arm.joint_angles()[joint_index] <= high,
        HomeScanSettings(),
        direction,
        sleep=arm.sleep,
        monotonic=arm.monotonic,
    ))

    assert result["center_joint_angle"] == pytest.approx(6.0 * direction, abs=0.5)
    assert result["sensor_width_degrees"] == pytest.approx(2.0, abs=0.5)
    assert arm.joint_angles()[joint_index] == pytest.approx(result["center_joint_angle"])
    for other, angle in enumerate(arm.joint_angles()):
        if other != joint_index:
            assert angle == pytest.approx(0.0, abs=1e-9)
    assert arm.speeds == [0.0] * 6


def test_home_scan_stops_the_motors_when_the_sensor_is_never_found():
    arm = VirtualArm()
    with pytest.raises(HomingError, match="not found within 180.0"):
        asyncio.run(home_joint(
            axis_for(arm, 0),
            lambda: False,
            HomeScanSettings(),
            1,
            sleep=arm.sleep,
            monotonic=arm.monotonic,
        ))
    assert arm.speeds == [0.0] * 6
    assert arm.joint_angles()[0] == pytest.approx(180.0, abs=2.0)


def test_gpio_home_sensors_are_active_low_per_joint():
    class Gpio:
        BCM, IN, PUD_UP = "bcm", "in", "up"

        def __init__(self):
            self.levels = {17: 0, 22: 1}
            self.calls = []

        def setmode(self, mode):
            self.calls.append(("mode", mode))

        def setup(self, pin, direction, pull_up_down):
            self.calls.append(("setup", pin, direction, pull_up_down))

        def input(self, pin):
            return self.levels[pin]

        def cleanup(self, pins):
            self.calls.append(("cleanup", tuple(pins)))

    gpio = Gpio()
    sensors = RpiGpioHomeSensors((17, None, 22, None, None, None), gpio=gpio)
    assert [sensors.has_sensor(joint) for joint in range(4)] == [True, False, True, False]
    assert sensors.is_active(0) is True
    assert sensors.is_active(2) is False
    with pytest.raises(ValueError, match="Joint 2 has no home sensor"):
        sensors.is_active(1)
    sensors.close()
    assert ("setup", 17, "in", "up") in gpio.calls
    assert gpio.calls[-1] == ("cleanup", (17, 22))


@pytest.fixture
def runtime(tmp_path):
    config = RobotConfig(
        mode="simulation",
        calibration_path=tmp_path / "calibration.json",
        home_scan=HomeScanSettings(
            speed_degrees_per_second=100.0, poll_interval_seconds=0.001
        ),
    )
    runtime = create_simulated_runtime(config)
    yield runtime
    runtime.close()


def test_motion_service_homes_configured_joints_under_the_safety_rules(runtime):
    assert runtime.motion.homing_joints == (1,)
    with pytest.raises(ValueError, match="confirmation"):
        runtime.submit(runtime.motion.home_joints(None, False), timeout=10)
    with pytest.raises(ValueError, match="No home sensor is configured for joint 2"):
        runtime.submit(runtime.motion.home_joints([1, 2], True), timeout=10)
    with pytest.raises(ValueError, match="distinct joint numbers"):
        runtime.submit(runtime.motion.home_joints([True], True), timeout=10)

    result = runtime.submit(runtime.motion.home_joints(None, True), timeout=30)
    assert [joint["joint"] for joint in result["joints"]] == [1]
    assert result["joints"][0]["center_joint_angle"] == pytest.approx(6.0, abs=0.5)

    runtime.submit(runtime.motion.emergency_stop(), timeout=10)
    with pytest.raises(SoftwareStopLatchedError):
        runtime.submit(runtime.motion.home_joints(None, True), timeout=10)


def test_homing_endpoint_and_button_require_csrf_and_confirmation(runtime):
    client = create_app(runtime).test_client()
    page = client.get("/").get_data(as_text=True)
    assert 'id="home-joints-button"' in page
    assert "disabled" not in re.search(
        r'<button[^>]*id="home-joints-button"[^>]*>', page
    ).group(0)
    token = re.search(r'<meta name="csrf-token" content="([^"]+)"', page).group(1)
    headers = {"X-CSRF-Token": token}

    assert client.post("/api/v1/homing", json={"operator_confirmed": True}).status_code == 403
    assert client.post("/api/v1/homing", json={}, headers=headers).status_code == 400
    response = client.post(
        "/api/v1/homing", json={"operator_confirmed": True}, headers=headers
    )
    assert response.status_code == 200
    assert response.get_json()["joints"][0]["joint"] == 1
