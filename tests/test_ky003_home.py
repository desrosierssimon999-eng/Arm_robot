import asyncio
from pathlib import Path
from runpy import run_path

import pytest


_script = run_path(
    str(Path(__file__).resolve().parents[1] / "explo" / "ky003_home.py")
)
HomeScanSettings = _script["HomeScanSettings"]
locate_sensor_edges = _script["locate_sensor_edges"]
motor_position_from_joint_angle = _script["motor_position_from_joint_angle"]
joint_angle_from_motor_position = _script["joint_angle_from_motor_position"]


class FakeAxis:
    def __init__(self):
        self.position = 0.0
        self.speed = 0.0

    async def set_speed_user(self, speed_user):
        self.speed = speed_user

    async def stop_motor(self):
        self.speed = 0.0

    async def get_current_position_user(self):
        return self.position

    async def move_to_position_abs_user(self, target, speed_user, wait=True):
        self.position = target


class FakeHomeSensor:
    def __init__(self, axis, active_window=(5.0, 7.0)):
        self.axis = axis
        self.active_window = active_window

    def input(self, pin):
        start, end = self.active_window
        return 0 if start <= self.axis.position <= end else 1


def test_joint_angle_and_motor_position_conversion_respects_direction():
    motor_position = motor_position_from_joint_angle(10, gear_ratio=13.5, direction_sign=-1)

    assert motor_position == -135
    assert joint_angle_from_motor_position(
        motor_position,
        gear_ratio=13.5,
        direction_sign=-1,
    ) == pytest.approx(10)


def test_home_scan_finds_sensor_edges_and_returns_to_midpoint():
    axis = FakeAxis()
    gpio = FakeHomeSensor(axis)
    clock = [0.0]

    async def fake_sleep(seconds):
        clock[0] += seconds
        axis.position += axis.speed * seconds

    settings = HomeScanSettings(
        sensor_pin=17,
        direction=1,
        coarse_step_degrees=10,
        speed_degrees_per_second=10,
        backoff_degrees=2,
        fine_step_degrees=0.5,
        max_seek_degrees=20,
        max_edge_search_degrees=10,
        poll_interval_seconds=0.01,
        debounce_samples=2,
    )

    result = asyncio.run(
        locate_sensor_edges(
            axis,
            gpio,
            settings,
            gear_ratio=1,
            direction_sign=1,
            sleep=fake_sleep,
            monotonic=lambda: clock[0],
            output=lambda _: None,
        )
    )

    assert result["start_joint_angle"] == pytest.approx(4.95)
    assert result["end_joint_angle"] == pytest.approx(6.95)
    assert result["center_joint_angle"] == pytest.approx(5.95)
    assert axis.position == pytest.approx(result["center_joint_angle"])
    assert axis.speed == 0


def test_home_scan_supports_reverse_direction():
    axis = FakeAxis()
    gpio = FakeHomeSensor(axis, active_window=(-7.0, -5.0))
    clock = [0.0]

    async def fake_sleep(seconds):
        clock[0] += seconds
        axis.position += axis.speed * seconds

    settings = HomeScanSettings(
        sensor_pin=17,
        direction=-1,
        coarse_step_degrees=10,
        speed_degrees_per_second=10,
        backoff_degrees=2,
        fine_step_degrees=0.5,
        max_seek_degrees=20,
        max_edge_search_degrees=10,
        poll_interval_seconds=0.01,
        debounce_samples=2,
    )

    result = asyncio.run(
        locate_sensor_edges(
            axis,
            gpio,
            settings,
            gear_ratio=1,
            direction_sign=1,
            sleep=fake_sleep,
            monotonic=lambda: clock[0],
            output=lambda _: None,
        )
    )

    assert result["start_joint_angle"] == pytest.approx(-4.95)
    assert result["end_joint_angle"] == pytest.approx(-6.95)
    assert result["center_joint_angle"] == pytest.approx(-5.95)
    assert axis.position == pytest.approx(result["center_joint_angle"])
