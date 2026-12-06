import pytest

from robot_arm.config import RobotConfig, camera_model_length_to_mm
from robot_arm.services.bottle_camera import (
    BottleCameraService,
    LatestFrameStore,
)


class FakeValue:
    def __init__(self, value):
        self.value = value

    def item(self):
        return self.value

    def tolist(self):
        return self.value


class FakeBox:
    def __init__(self, confidence, coordinates):
        self.conf = [FakeValue(confidence)]
        self.xyxy = [FakeValue(coordinates)]


def test_latest_frame_store_returns_only_newest_frame():
    frames = LatestFrameStore()
    frames.publish(b"old")
    frames.publish(b"new")

    frame, sequence = frames.wait_for_frame(0)

    assert frame == b"new"
    assert sequence == 2


def test_tracking_servo_angle_moves_in_expected_direction_and_clamps():
    assert BottleCameraService._next_servo_angle(30, 500, 640, 1) > 30
    assert BottleCameraService._next_servo_angle(30, 100, 640, 1) < 30
    assert BottleCameraService._next_servo_angle(30, 321, 640, 1) == 30
    assert BottleCameraService._next_servo_angle(170, 640, 640, 1) == 175


def test_best_bottle_bbox_uses_highest_confidence():
    boxes = [
        FakeBox(0.7, [10, 20, 30, 60]),
        FakeBox(0.9, [100, 40, 140, 80]),
    ]

    assert BottleCameraService._best_bottle_bbox(boxes) == (100.0, 40.0, 140.0, 80.0)
    assert BottleCameraService._best_bottle_bbox([]) is None


def test_camera_angle_uses_calibration_offset_and_gear_ratio():
    angle = BottleCameraService._camera_angle_for(90, offset_degrees=120)

    assert angle == pytest.approx(90)


def test_camera_model_coordinates_convert_centimeters_to_millimeters():
    config = RobotConfig(mode="simulation", camera_fixed_y=-15.0)

    assert camera_model_length_to_mm(38.0) == 380.0
    assert camera_model_length_to_mm(-15.0) == -150.0
    assert config.camera_fixed_y_mm == -150.0


def test_service_starts_unavailable_until_hardware_worker_runs():
    service = BottleCameraService(RobotConfig(mode="simulation"))

    assert service.status() == {
        "available": False,
        "state": "stopped",
        "following": False,
        "error": None,
        "fixed_y": -25.0,
        "fixed_y_mm": -250.0,
        "arm_target_z": 240.0,
        "servo_angle": 76.0,
        "camera_angle": round(service._camera_angle, 2),
        "predicted_x": None,
        "predicted_x_mm": None,
        "bbox_center": None,
    }
    with pytest.raises(RuntimeError, match="not ready"):
        service.set_following(True)
