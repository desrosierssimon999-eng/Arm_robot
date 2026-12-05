from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
from runpy import run_path
from pathlib import Path
import sys
import threading
import types

import pytest


_script = run_path(str(Path(__file__).resolve().parents[1] / "bottle_follower.py"))
compute_servo_angle = _script["compute_servo_angle"]
get_bottle_center = _script["get_bottle_center"]
wait_for_frame_interval = _script["wait_for_frame_interval"]
wait_for_servo_motion = _script["wait_for_servo_motion"]
settle_and_release_camera_servo = _script["settle_and_release_camera_servo"]
configure_camera_servo = _script["configure_camera_servo"]
capture_latest_frames = _script["capture_latest_frames"]
LatestFrameBuffer = _script["LatestFrameBuffer"]
make_stream_handler = _script["make_stream_handler"]
load_detection_model = _script["load_detection_model"]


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


class FakeModel:
    def __init__(self, path):
        self.path = path
        self.device = None

    def to(self, device):
        self.device = device
        return self


def test_servo_stays_still_inside_center_deadband():
    assert compute_servo_angle(90, 330, 320, 640) == 90


def test_servo_moves_toward_bottle_and_respects_direction_setting():
    assert compute_servo_angle(90, 500, 320, 640, direction=1) > 90
    assert compute_servo_angle(90, 500, 320, 640, direction=-1) < 90


def test_servo_angle_is_limited_to_safe_configured_travel():
    assert compute_servo_angle(149, 640, 320, 640) == 150
    assert compute_servo_angle(31, 0, 320, 640) == 30


def test_bottle_center_comes_from_highest_confidence_detection():
    boxes = [
        FakeBox(0.7, [10, 20, 30, 60]),
        FakeBox(0.9, [100, 40, 140, 80]),
    ]

    assert get_bottle_center(boxes) == (120, 60)
    assert get_bottle_center([]) is None


def test_frame_interval_waits_for_half_second_cadence(monkeypatch):
    sleeps = []
    follower_time = _script["time"]
    monkeypatch.setattr(follower_time, "monotonic", lambda: 10.25)
    monkeypatch.setattr(follower_time, "sleep", sleeps.append)

    wait_for_frame_interval(10.0)

    assert sleeps == [0.25]


def test_frame_interval_does_not_wait_when_processing_takes_longer(monkeypatch):
    sleeps = []
    follower_time = _script["time"]
    monkeypatch.setattr(follower_time, "monotonic", lambda: 10.75)
    monkeypatch.setattr(follower_time, "sleep", sleeps.append)

    wait_for_frame_interval(10.0)

    assert sleeps == []


def test_servo_settling_waits_for_configured_duration(monkeypatch):
    sleeps = []
    follower_time = _script["time"]
    monkeypatch.setattr(follower_time, "sleep", sleeps.append)

    wait_for_servo_motion(settle_seconds=0.75)

    assert sleeps == [0.75]


def test_camera_servo_uses_calibrated_pulse_range():
    class Servo:
        pulse_range = None
        actuation_range = None

        def set_pulse_width_range(self, minimum, maximum):
            self.pulse_range = (minimum, maximum)

    servo = Servo()

    configure_camera_servo(servo)

    assert servo.pulse_range == (1000, 2000)
    assert servo.actuation_range == 180


def test_camera_servo_signal_is_released_after_settling(monkeypatch):
    events = []
    follower_time = _script["time"]
    monkeypatch.setattr(follower_time, "sleep", lambda seconds: events.append("settled"))

    class Servo:
        @property
        def angle(self):
            return None

        @angle.setter
        def angle(self, value):
            events.append(("angle", value))

    settle_and_release_camera_servo(Servo())

    assert events == ["settled", ("angle", None)]


def test_capture_worker_exposes_newest_frame_when_stopped():
    class Capture:
        frames = iter([b"old-frame", b"new-frame"])

        def read(self):
            try:
                return True, next(self.frames)
            except StopIteration:
                return False, None

    frame_buffer = LatestFrameBuffer()
    stop_event = threading.Event()

    capture_latest_frames(Capture(), frame_buffer, stop_event)

    frame, sequence = frame_buffer.wait_for_frame(0)
    assert frame == b"new-frame"
    assert sequence == 2
    assert frame_buffer.closed


def test_headless_camera_open_error_is_not_masked_by_gui_cleanup(monkeypatch):
    class ClosedCapture:
        released = False

        def isOpened(self):
            return False

        def release(self):
            self.released = True

    capture = ClosedCapture()

    def unexpected_gui_cleanup():
        raise AssertionError("Headless mode must not call GUI cleanup")

    fake_cv2 = types.SimpleNamespace(
        VideoCapture=lambda _: capture,
        destroyAllWindows=unexpected_gui_cleanup,
    )
    fake_torch = types.SimpleNamespace(
        cuda=types.SimpleNamespace(is_available=lambda: False)
    )
    fake_servokit = types.ModuleType("adafruit_servokit")
    fake_servokit.ServoKit = lambda **_: None
    fake_ultralytics = types.ModuleType("ultralytics")
    fake_ultralytics.YOLO = lambda _: None

    monkeypatch.setitem(sys.modules, "cv2", fake_cv2)
    monkeypatch.setitem(sys.modules, "torch", fake_torch)
    monkeypatch.setitem(sys.modules, "adafruit_servokit", fake_servokit)
    monkeypatch.setitem(sys.modules, "ultralytics", fake_ultralytics)
    monkeypatch.setattr(sys, "argv", ["bottle_follower.py", "--headless"])
    monkeypatch.setitem(_script, "load_detection_model", lambda *_: object())

    with pytest.raises(RuntimeError, match="Could not open camera at index 0"):
        _script["main"]()

    assert capture.released


def test_browser_stream_serves_published_jpeg_frame():
    frame_buffer = LatestFrameBuffer()
    server = ThreadingHTTPServer(
        ("127.0.0.1", 0),
        make_stream_handler(frame_buffer),
    )
    server_thread = threading.Thread(target=server.serve_forever, daemon=True)
    server_thread.start()
    frame_buffer.publish(b"fake-jpeg-frame")

    connection = HTTPConnection("127.0.0.1", server.server_port, timeout=2)
    try:
        connection.request("GET", "/stream.mjpg")
        response = connection.getresponse()
        assert response.status == 200
        assert response.getheader("Content-Type").startswith(
            "multipart/x-mixed-replace"
        )
        assert response.readline() == b"--frame\r\n"

        headers = {}
        while True:
            line = response.readline()
            if line == b"\r\n":
                break
            name, value = line.decode("ascii").split(":", 1)
            headers[name.lower()] = value.strip()

        assert response.read(int(headers["content-length"])) == b"fake-jpeg-frame"
    finally:
        connection.close()
        frame_buffer.close()
        server.shutdown()
        server.server_close()
        server_thread.join()


def test_detection_model_uses_preexported_ncnn_without_torch_device_move(tmp_path):
    ncnn_model_path = tmp_path / "ncnn-model"
    ncnn_model_path.mkdir()
    models = []

    def make_model(path):
        model = FakeModel(path)
        models.append(model)
        return model

    model = load_detection_model(make_model, False, str(ncnn_model_path))

    assert model.path == str(ncnn_model_path)
    assert model.device is None
    assert models == [model]


def test_detection_model_falls_back_to_cpu_pytorch(tmp_path):
    models = []

    def make_model(path):
        model = FakeModel(path)
        models.append(model)
        return model

    model = load_detection_model(make_model, False, str(tmp_path / "missing"))

    assert model.path == "yolo26n.pt"
    assert model.device == "cpu"
    assert models == [model]
