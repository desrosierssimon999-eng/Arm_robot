import sys
from types import SimpleNamespace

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


@pytest.mark.parametrize(
    ("device", "camera_index", "expected"),
    [
        (None, None, "/dev/video3"),
        ("/dev/v4l/by-id/example", None, "/dev/v4l/by-id/example"),
        ("/dev/video1", 0, 0),
    ],
)
def test_service_opens_configured_camera(monkeypatch, device, camera_index, expected):
    if device is None:
        monkeypatch.delenv("CAMERA_DEVICE", raising=False)
    else:
        monkeypatch.setenv("CAMERA_DEVICE", device)
    opened = []
    released = []
    capture = SimpleNamespace(
        isOpened=lambda: False,
        release=lambda: released.append(True),
    )
    monkeypatch.setitem(
        sys.modules, "cv2",
        SimpleNamespace(VideoCapture=lambda path: opened.append(path) or capture),
    )
    monkeypatch.setitem(
        sys.modules, "adafruit_servokit", SimpleNamespace(ServoKit=object),
    )
    service = BottleCameraService(RobotConfig.from_env(), camera_index=camera_index)

    service._run()

    assert opened == [expected]
    assert released == [True]
    assert service.status()["error"] == f"Could not open camera device {expected}"


def test_camera_device_cannot_be_empty(monkeypatch):
    monkeypatch.setenv("CAMERA_DEVICE", " ")
    with pytest.raises(ValueError, match="CAMERA_DEVICE"):
        RobotConfig.from_env()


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


def test_tracking_direction_uses_config_default_and_allows_env_override(monkeypatch):
    monkeypatch.setattr(RobotConfig, "camera_servo_direction", -1)
    monkeypatch.delenv("CAMERA_SERVO_DIRECTION", raising=False)
    default_direction = RobotConfig.from_env().camera_servo_direction
    assert BottleCameraService._next_servo_angle(76, 500, 640, default_direction) < 76

    monkeypatch.setenv("CAMERA_SERVO_DIRECTION", "1")
    override_direction = RobotConfig.from_env().camera_servo_direction
    assert BottleCameraService._next_servo_angle(76, 500, 640, override_direction) > 76


def test_tilt_configuration_validates_and_accepts_overrides(monkeypatch):
    monkeypatch.setenv("CAMERA_TILT_SERVO_CHANNEL", "12")
    monkeypatch.setenv("CAMERA_TILT_SERVO_DIRECTION", "1")
    config = RobotConfig.from_env()
    assert config.camera_tilt_servo_channel == 12
    assert config.camera_tilt_servo_direction == 1
    assert BottleCameraService._next_servo_angle(90, 100, 480, 1) < 90
    assert BottleCameraService._next_servo_angle(90, 100, 480, -1) > 90
    assert BottleCameraService._next_servo_angle(90, 241, 480, -1) == 90
    with pytest.raises(ValueError, match="CAMERA_TILT_SERVO_DIRECTION"):
        RobotConfig(camera_tilt_servo_direction=0)
    with pytest.raises(ValueError, match="CAMERA_TILT_SERVO_CHANNEL"):
        RobotConfig(camera_tilt_servo_channel=16)


def test_second_camera_configuration_rejects_conflicts_and_invalid_settings(monkeypatch, tmp_path):
    config = RobotConfig(mode="hardware")
    assert (config.camera_device, config.camera2_device) == ("/dev/video3", "/dev/video1")
    assert (config.camera2_servo_channel, config.camera2_servo_direction) == (12, 1)
    assert (config.camera2_tilt_servo_channel, config.camera2_tilt_servo_direction) == (13, -1)
    monkeypatch.setenv("CAMERA2_DEVICE", "/dev/video8")
    monkeypatch.setenv("CAMERA2_SERVO_CHANNEL", "7")
    monkeypatch.setenv("CAMERA2_SERVO_DIRECTION", "1")
    override = RobotConfig.from_env()
    assert (override.camera2_device, override.camera2_servo_channel, override.camera2_servo_direction) == (
        "/dev/video8", 7, 1
    )
    with pytest.raises(ValueError, match="separate PCA9685 channels"):
        RobotConfig(mode="hardware", camera2_servo_channel=14)
    with pytest.raises(ValueError, match="separate PCA9685 channels"):
        RobotConfig(mode="hardware", camera2_tilt_servo_channel=12)
    with pytest.raises(ValueError, match="CAMERA2_TILT_SERVO_CHANNEL"):
        RobotConfig(camera2_tilt_servo_channel=16)
    with pytest.raises(ValueError, match="CAMERA2_TILT_SERVO_DIRECTION"):
        RobotConfig(camera2_tilt_servo_direction=0)
    with pytest.raises(ValueError, match="CAMERA2_SERVO_CHANNEL"):
        RobotConfig(camera2_servo_channel=16)
    with pytest.raises(ValueError, match="CAMERA2_SERVO_DIRECTION"):
        RobotConfig(camera2_servo_direction=0)
    with pytest.raises(ValueError, match="CAMERA2_DEVICE"):
        RobotConfig(camera2_device="")
    device = tmp_path / "device"
    device.touch()
    alias = tmp_path / "alias"
    alias.symlink_to(device)
    with pytest.raises(ValueError, match="different devices"):
        RobotConfig(mode="hardware", camera_device=str(device), camera2_device=str(alias))


@pytest.mark.parametrize(
    ("following", "boxes", "expected_angle", "expected_tilt"),
    [
        (True, [FakeBox(0.9, [400, 20, 500, 140])], 110, 136),
        (True, [FakeBox(0.9, [100, 20, 200, 140])], 63, 136),
        (True, [FakeBox(0.9, [310, 240, 330, 400])], 90, 90),
        (False, [FakeBox(0.9, [400, 20, 500, 140])], 90, 90),
        (True, [], 90, 90),
    ],
)
def test_camera2_worker_tracks_bottle_top_without_prediction(
    monkeypatch, following, boxes, expected_angle, expected_tilt
):
    from robot_arm.services import bottle_camera

    frame = SimpleNamespace(shape=(480, 640, 3))
    result = SimpleNamespace(boxes=boxes, plot=lambda: frame)
    predictions = []
    detector = SimpleNamespace(predict=lambda **kwargs: predictions.append(kwargs) or [result])
    opened = []
    released = []
    capture = SimpleNamespace(isOpened=lambda: True, release=lambda: released.append(True))
    cv2 = SimpleNamespace(
        VideoCapture=lambda device: opened.append(device) or capture,
        imencode=lambda *args: (True, SimpleNamespace(tobytes=lambda: b"jpeg")),
        IMWRITE_JPEG_QUALITY=1,
    )

    class Servo:
        def __init__(self):
            self.values = []

        def set_pulse_width_range(self, minimum, maximum):
            assert (minimum, maximum) == (1000, 2000)

        @property
        def angle(self):
            return self.values[-1] if self.values else None

        @angle.setter
        def angle(self, value):
            self.values.append(value)

    servos = {}
    channels = []
    board = SimpleNamespace(
        servo=lambda channel: channels.append(channel) or servos.setdefault(channel, Servo())
    )
    service = BottleCameraService(RobotConfig(mode="simulation"), camera_number=2, board=board)
    if following:
        service._follow_event.set()
    overlay = []
    monkeypatch.setitem(sys.modules, "cv2", cv2)
    monkeypatch.setattr(bottle_camera.time, "sleep", lambda _: None)
    monkeypatch.setattr(service, "_capture_frames", lambda _: None)
    monkeypatch.setattr(service, "_load_models", lambda: (detector, None, None))
    monkeypatch.setattr(service, "_predict_x", lambda *args: pytest.fail("camera 2 must not predict X"))
    monkeypatch.setattr(service, "_draw_camera2_overlay", lambda *args: overlay.append(args))

    class Frames:
        sequence = 0
        closed = False
        calls = 0

        def wait_for_frame(self, sequence, timeout):
            self.calls += 1
            if self.calls == 1:
                return frame, 1
            service._stop_event.set()
            return None, sequence

        def close(self):
            self.closed = True

    service._camera_frames = Frames()
    service._run()
    assert opened == ["/dev/video1"]
    assert channels == [12, 13]
    assert servos[12].values[0] == servos[13].values[0] == 90
    assert servos[12].values[-1] is servos[13].values[-1] is None
    assert service.status()["error"] is None
    assert service.status()["servo_angle"] == expected_angle
    assert service.status()["tilt_servo_angle"] == expected_tilt
    assert "predicted_x" not in service.status()
    assert predictions[0]["classes"] == [39]
    assert overlay[0][-1] == (
        ((boxes[0].xyxy[0].tolist()[0] + boxes[0].xyxy[0].tolist()[2]) / 2,
         boxes[0].xyxy[0].tolist()[1]) if boxes else None
    )
    assert released == [True]


def test_camera2_loads_detector_without_position_model(monkeypatch):
    service = BottleCameraService(RobotConfig(mode="simulation"), camera_number=2)
    detector = object()
    monkeypatch.setitem(sys.modules, "ultralytics", SimpleNamespace(YOLO=lambda path: detector))
    monkeypatch.setitem(sys.modules, "camera.camera1_pos_inference", None)
    assert service._load_models() == (detector, None, None)


def test_camera2_overlay_reports_horizontal_and_vertical_alignment():
    calls = []
    texts = []
    cv2 = SimpleNamespace(
        line=lambda frame, start, end, color, thickness: calls.append((start, end, color)),
        circle=lambda *args: None,
        putText=lambda frame, text, *args: texts.append(text),
        FONT_HERSHEY_SIMPLEX=0,
        LINE_AA=0,
    )
    BottleCameraService._draw_camera2_overlay(
        cv2, SimpleNamespace(shape=(480, 640, 3)), 90, 90, (321, 241)
    )
    assert calls == [((320, 240), (321, 241), (0, 255, 0))]
    assert "Horizontal offset: +1.0 px" in texts
    assert "Vertical offset: +1.0 px" in texts


@pytest.mark.parametrize(
    ("following", "boxes", "expected_pan", "expected_tilt"),
    [
        (True, [FakeBox(0.9, [400, 100, 500, 300])], 56, 99),
        (True, [FakeBox(0.9, [310, 100, 330, 300])], 76, 99),
        (True, [FakeBox(0.9, [400, 240, 500, 440])], 56, 90),
        (False, [FakeBox(0.9, [400, 100, 500, 300])], 76, 90),
        (True, [], 76, 90),
    ],
)
def test_camera_worker_tracks_bottle_top_and_keeps_model_center(
    monkeypatch, following, boxes, expected_pan, expected_tilt
):
    from robot_arm.services import bottle_camera

    service = BottleCameraService(
        RobotConfig(mode="simulation", camera_tilt_servo_direction=-1)
    )
    if following:
        service._follow_event.set()
    frame = SimpleNamespace(shape=(480, 640, 3))
    result = SimpleNamespace(boxes=boxes, plot=lambda: frame)
    detector = SimpleNamespace(predict=lambda **kwargs: [result])
    model_inputs = []
    overlay = []

    class Servo:
        def __init__(self):
            self.values = []

        def set_pulse_width_range(self, minimum, maximum):
            assert (minimum, maximum) == (1000, 2000)

        @property
        def angle(self):
            return self.values[-1] if self.values else None

        @angle.setter
        def angle(self, value):
            self.values.append(value)

    servos = [Servo() for _ in range(16)]
    resets = []
    kit = SimpleNamespace(servo=servos, _pca=SimpleNamespace(deinit=lambda: resets.append(True)))
    capture = SimpleNamespace(isOpened=lambda: True, release=lambda: None)
    cv2 = SimpleNamespace(
        VideoCapture=lambda _: capture,
        imencode=lambda *args: (True, SimpleNamespace(tobytes=lambda: b"jpeg")),
        IMWRITE_JPEG_QUALITY=1,
    )
    monkeypatch.setitem(sys.modules, "cv2", cv2)
    monkeypatch.setitem(sys.modules, "adafruit_servokit", SimpleNamespace(ServoKit=lambda **_: kit))
    monkeypatch.setattr(bottle_camera.time, "sleep", lambda _: None)
    monkeypatch.setattr(service, "_capture_frames", lambda _: None)
    monkeypatch.setattr(service, "_load_models", lambda: (detector, {}, []))
    monkeypatch.setattr(service, "_predict_x", lambda bundle, columns, values: model_inputs.append(values) or 1)
    monkeypatch.setattr(service, "_draw_overlay", lambda *args, **kwargs: overlay.append(kwargs))

    class Frames:
        sequence = 0
        closed = False
        calls = 0

        def wait_for_frame(self, sequence, timeout):
            self.calls += 1
            if self.calls == 1:
                return frame, 1
            service._stop_event.set()
            return None, sequence

        def close(self):
            self.closed = True

    service._camera_frames = Frames()
    service._run()

    assert service.status()["error"] is None
    assert service.status()["servo_angle"] == expected_pan
    assert service.status()["tilt_servo_angle"] == expected_tilt
    assert servos[14].values[0] == 76
    assert servos[15].values[0] == 90
    assert servos[14].values[-1] is None
    assert servos[15].values[-1] is None
    assert resets == []
    if boxes:
        x1, y1, x2, y2 = boxes[0].xyxy[0].tolist()
        assert model_inputs[0]["bbox_y_center"] == (y1 + y2) / 2
        assert overlay[0]["bottle_top"] == ((x1 + x2) / 2, y1)
    else:
        assert model_inputs == []
        assert overlay[0]["bottle_top"] is None


def test_best_bottle_bbox_uses_highest_confidence():
    boxes = [
        FakeBox(0.7, [10, 20, 30, 60]),
        FakeBox(0.9, [100, 40, 140, 80]),
    ]

    assert BottleCameraService._best_bottle_bbox(boxes) == (100.0, 40.0, 140.0, 80.0)
    assert BottleCameraService._best_bottle_bbox([]) is None


@pytest.mark.parametrize(
    ("center", "expected_color", "expected_text"),
    [
        ((322.0, 242.0), (0, 255, 0), "Horizontal offset: +2.0 px"),
        ((320.0, 242.5), (0, 0, 255), "Horizontal offset: +0.0 px"),
        ((317.5, 200.0), (0, 0, 255), "Horizontal offset: -2.5 px"),
        ((322.5, 240.0), (0, 0, 255), "Horizontal offset: +2.5 px"),
        ((320.0, 240.0), (0, 255, 0), "Horizontal offset: +0.0 px"),
    ],
)
def test_overlay_shows_alignment_with_tracking_threshold(center, expected_color, expected_text):
    calls = []
    texts = []
    cv2 = SimpleNamespace(
        line=lambda frame, start, end, color, thickness: calls.append(
            ("line", start, end, color)
        ),
        circle=lambda frame, point, radius, color, thickness: calls.append(
            ("circle", point, color)
        ),
        putText=lambda frame, text, *args: texts.append(text),
        FONT_HERSHEY_SIMPLEX=0,
        LINE_AA=0,
    )
    frame = SimpleNamespace(shape=(480, 640, 3))

    BottleCameraService._draw_overlay(
        cv2, frame, fixed_y=0, servo_angle=0, tilt_servo_angle=90, camera_angle=0,
        predicted_x=None, bottle_top=center,
    )

    assert calls[0] == ("line", (320, 240), tuple(round(n) for n in center), expected_color)
    assert len(calls) == 3
    assert all(call[-1] == expected_color for call in calls)
    assert expected_text in texts
    assert f"Vertical offset: {center[1] - 240:+.1f} px" in texts


def test_overlay_has_no_alignment_line_without_bottle():
    calls = []
    texts = []
    cv2 = SimpleNamespace(
        line=lambda *args: calls.append("line"),
        circle=lambda *args: calls.append("circle"),
        putText=lambda frame, text, *args: texts.append(text),
        FONT_HERSHEY_SIMPLEX=0,
        LINE_AA=0,
    )
    BottleCameraService._draw_overlay(
        cv2, SimpleNamespace(shape=(480, 640, 3)), fixed_y=0, servo_angle=0,
        tilt_servo_angle=90, camera_angle=0, predicted_x=None, bottle_top=None,
    )

    assert not calls
    assert "Horizontal offset: unavailable" in texts
    assert "Vertical offset: unavailable" in texts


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
        "tilt_servo_angle": 90.0,
        "camera_angle": round(service._camera_angle, 2),
        "predicted_x": None,
        "predicted_x_mm": None,
        "bbox_center": None,
    }
    with pytest.raises(RuntimeError, match="not ready"):
        service.set_following(True)
