import asyncio
import re

import pytest

from robot_arm.config import RobotConfig
from robot_arm.kinematics.motor_mapping import (
    joint_angles_from_motor_positions,
    motor_positions_for_joint_angles,
)
from robot_arm.runtime import create_hardware_runtime, create_simulated_runtime
from robot_arm.services.calibration import CalibrationManager, CalibrationStore
from robot_arm.services.motion import MotionService
from robot_arm.services.settings import ControlSettings
from robot_arm.hardware.simulation import SimulatedArm, SimulatedGripper
from robot_arm.web.app import create_app


def test_cartesian_motor_speeds_use_two_joint_speed_groups(tmp_path):
    config = RobotConfig(
        calibration_path=tmp_path / "calibration.json",
        cartesian_joint_speed_degrees_per_second=2.0,
        cartesian_wrist_joint_speed_degrees_per_second=5.0,
    )
    service = MotionService(
        SimulatedArm(),
        SimulatedGripper(),
        config,
        ControlSettings(config),
        CalibrationStore(config.calibration_path),
    )

    speeds = tuple(
        service._cartesian_motor_speed(index, ratio)
        for index, ratio in enumerate(config.joint_gear_ratios)
    )

    assert speeds == pytest.approx((
        2.0 * config.joint_gear_ratios[0],
        2.0 * config.joint_gear_ratios[1],
        2.0 * config.joint_gear_ratios[2],
        5.0 * config.joint_gear_ratios[3],
        5.0 * config.joint_gear_ratios[4],
        5.0 * config.joint_gear_ratios[5],
    ))


def test_differential_wrist_mapping_round_trips_with_signs_and_zero_offsets():
    gear_ratios = (13.5, 150.0, 150.0, 48.0, 67.82, 67.82)
    direction_signs = (1, -1, 1, -1, -1, 1)
    offsets = (2.0, -3.0, 4.0, 5.0, -6.0, 7.0)
    joint_angles = (10.0, -20.0, 30.0, -40.0, 3.0, 7.0)

    motor_positions = motor_positions_for_joint_angles(
        joint_angles,
        gear_ratios=gear_ratios,
        direction_signs=direction_signs,
        zero_offsets_degrees=offsets,
    )
    converted_angles = joint_angles_from_motor_positions(
        motor_positions,
        gear_ratios=gear_ratios,
        direction_signs=direction_signs,
        zero_offsets_degrees=offsets,
    )

    assert motor_positions[4] == pytest.approx(
        (
            joint_angles[4]
            - offsets[4]
            + joint_angles[5]
            - offsets[5]
        )
        * gear_ratios[4]
        * direction_signs[4]
    )
    assert converted_angles == pytest.approx(joint_angles)


def test_saved_calibration_is_pending_until_operator_confirmation(tmp_path):
    config = RobotConfig(calibration_path=tmp_path / "calibration.json")
    store = CalibrationStore(config.calibration_path)
    first_run = CalibrationManager(store, config)
    captured = first_run.capture_from_motor_positions((0.0,) * 6)
    assert captured == pytest.approx((0.0,) * 6)

    restarted = CalibrationManager(CalibrationStore(config.calibration_path), config)
    assert restarted.requires_confirmation
    assert restarted.active_offsets_degrees is None
    assert restarted.confirm_stored_calibration() == pytest.approx(captured)
    assert restarted.status()["state"] == "active"


def test_calibration_rejects_non_object_json(tmp_path):
    path = tmp_path / "calibration.json"
    path.write_text("[]", encoding="utf-8")

    with pytest.raises(ValueError, match="JSON object"):
        CalibrationStore(path).load()


def test_hardware_runtime_requires_authentication_before_loading_drivers(monkeypatch):
    monkeypatch.delenv("ROBOT_AUTH_USER", raising=False)
    monkeypatch.delenv("ROBOT_AUTH_PASSWORD", raising=False)
    config = RobotConfig(mode="hardware")

    with pytest.raises(RuntimeError, match="ROBOT_AUTH_USER"):
        create_hardware_runtime(config)


def test_hardware_mode_rejects_non_loopback_bind():
    with pytest.raises(ValueError, match="bind to loopback"):
        RobotConfig(mode="hardware", web_host="0.0.0.0")


def test_runtime_and_web_app_can_be_exercised_without_hardware(tmp_path):
    config = RobotConfig(
        mode="simulation",
        calibration_path=tmp_path / "calibration.json",
    )
    runtime = create_simulated_runtime(config)
    try:
        app = create_app(runtime)
        client = app.test_client()
        page = client.get("/")
        token = re.search(
            r'<meta name="csrf-token" content="([^"]+)"',
            page.get_data(as_text=True),
        ).group(1)

        assert page.status_code == 200
        response = client.post(
            "/api/v1/manual/rot_clockwise2",
            headers={"X-CSRF-Token": token},
        )
        assert response.status_code == 200
        assert response.get_json()["command"] == "rot_clockwise2"
        positions = runtime.submit(runtime.arm.read_positions(), timeout=5)
        assert positions[4] == pytest.approx(250.0)
        assert positions[5] == pytest.approx(-250.0)
    finally:
        runtime.close()


def test_manual_commands_share_a_lock_and_do_not_lose_encoder_updates(tmp_path):
    class DelayedArm(SimulatedArm):
        async def move_motor_to(self, motor_index, target_position, speed_user):
            if motor_index == 0 and not self.release_move.is_set():
                self.move_started.set()
                await self.release_move.wait()
            await super().move_motor_to(motor_index, target_position, speed_user)

    async def scenario():
        config = RobotConfig(calibration_path=tmp_path / "calibration.json")
        arm = DelayedArm()
        arm.move_started = asyncio.Event()
        arm.release_move = asyncio.Event()
        service = MotionService(
            arm,
            SimulatedGripper(),
            config,
            ControlSettings(config),
            CalibrationStore(config.calibration_path),
        )
        first = asyncio.create_task(service.move_manual("forward"))
        await arm.move_started.wait()
        second = asyncio.create_task(service.move_manual("forward"))
        await asyncio.sleep(0)
        assert not second.done()
        arm.release_move.set()
        await asyncio.gather(first, second)
        assert (await arm.read_positions())[0] == pytest.approx(400.0)

    asyncio.run(scenario())
