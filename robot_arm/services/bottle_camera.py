"""Background camera preview, bottle tracking, and position inference service."""

import logging
from pathlib import Path
import threading
import time

from camera.camera1_calibration import (
    CALIBRATION_DATA,
    CAM1_POS,
    GEAR_RATIO,
    calibrate_offset,
)
from ..config import camera_model_length_to_mm
from ..hardware.pca9685 import Pca9685Board


_LOGGER = logging.getLogger(__name__)
_ROOT = Path(__file__).resolve().parents[2]
_MODEL_DIR = _ROOT / "camera" / "model"
_NCNN_MODEL_PATH = _ROOT / "yolo26n_ncnn_model"
_PYTORCH_MODEL_PATH = _ROOT / "yolo26n.pt"
_START_ANGLE = 76.0
_TILT_START_ANGLE = 90.0
_MIN_ANGLE = 5.0
_MAX_ANGLE = 175.0
_CENTER_DEADBAND_PIXELS = 2
_MAX_SERVO_STEP_DEGREES = 50
_MAX_TILT_STEP_DEGREES = 15
_SERVO_SETTLE_SECONDS = 1.0


class LatestFrameStore:
    def __init__(self):
        self._condition = threading.Condition()
        self._frame = None
        self._sequence = 0
        self._closed = False

    @property
    def sequence(self):
        with self._condition:
            return self._sequence

    @property
    def closed(self):
        with self._condition:
            return self._closed

    def publish(self, frame):
        with self._condition:
            if self._closed:
                return
            self._frame = frame
            self._sequence += 1
            self._condition.notify_all()

    def close(self):
        with self._condition:
            self._closed = True
            self._condition.notify_all()

    def wait_for_frame(self, after_sequence, timeout=5):
        with self._condition:
            available = self._condition.wait_for(
                lambda: self._closed or self._sequence > after_sequence,
                timeout=timeout,
            )
            if not available or self._sequence <= after_sequence:
                return None, after_sequence
            return self._frame, self._sequence


class BottleCameraService:
    def __init__(self, config, camera_index=None, *, camera_number=1, board=None):
        if camera_number not in (1, 2):
            raise ValueError("Camera number must be 1 or 2")
        self.config = config
        self.camera_number = camera_number
        device = config.camera_device if camera_number == 1 else config.camera2_device
        self.camera_index = device if camera_index is None else camera_index
        self._board = board if board is not None else Pca9685Board()
        self._start_angle = _START_ANGLE if camera_number == 1 else 90.0
        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._follow_event = threading.Event()
        self._camera_frames = LatestFrameStore()
        self._preview_frames = LatestFrameStore()
        self._thread = None
        self._capture_thread = None
        self._state = "stopped"
        self._error = None
        self._servo_angle = self._start_angle
        self._tilt_servo_angle = _TILT_START_ANGLE
        self._offset_degrees = (
            calibrate_offset(CALIBRATION_DATA, CAM1_POS, GEAR_RATIO)
            if camera_number == 1 else None
        )
        self._camera_angle = (
            self._camera_angle_for(_START_ANGLE, self._offset_degrees)
            if camera_number == 1 else 0.0
        )
        self._previous_servo_angle = self._start_angle
        self._approach_direction = config.camera_servo_clockwise_angle_sign
        self._predicted_x = None
        self._bbox_center = None

    @staticmethod
    def _camera_angle_for(servo_angle, offset_degrees=None):
        if offset_degrees is None:
            offset_degrees = calibrate_offset(CALIBRATION_DATA, CAM1_POS, GEAR_RATIO)
        return offset_degrees - servo_angle / GEAR_RATIO

    @staticmethod
    def _next_servo_angle(
        current_angle, center_x, frame_width, direction,
        max_step=_MAX_SERVO_STEP_DEGREES,
    ):
        if frame_width <= 0:
            raise ValueError("Frame width must be positive")
        error = center_x - frame_width / 2
        if abs(error) <= _CENTER_DEADBAND_PIXELS:
            return current_angle
        proportional_step = round(
            abs(error) / (frame_width / 2) * max_step
        )
        step = max(1, min(max_step, proportional_step))
        angle_direction = direction if error > 0 else -direction
        return max(
            _MIN_ANGLE,
            min(_MAX_ANGLE, current_angle + angle_direction * step),
        )

    def start(self):
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return self.status()
            self._stop_event.clear()
            self._follow_event.clear()
            self._state = "starting"
            self._error = None
            self._camera_frames = LatestFrameStore()
            self._preview_frames = LatestFrameStore()
            self._thread = threading.Thread(
                target=self._run,
                name="bottle-camera-service",
                daemon=True,
            )
            self._thread.start()
        return self.status()

    def set_following(self, enabled):
        if type(enabled) is not bool:
            raise ValueError("enabled must be a boolean")
        with self._lock:
            if self._state in ("stopped", "error"):
                raise RuntimeError("Camera service is not ready")
            if enabled:
                self._follow_event.set()
            else:
                self._follow_event.clear()
        return self.status()

    def status(self):
        with self._lock:
            status = {
                "available": self._state not in ("stopped", "error"),
                "state": self._state,
                "following": self._follow_event.is_set(),
                "error": self._error,
                "servo_angle": round(self._servo_angle, 2),
                "bbox_center": self._bbox_center,
            }
            status["tilt_servo_angle"] = round(self._tilt_servo_angle, 2)
            if self.camera_number == 2:
                return status
            status.update({
                "fixed_y": self.config.camera_fixed_y,
                "fixed_y_mm": self.config.camera_fixed_y_mm,
                "arm_target_z": self.config.camera_arm_target_z,
                "camera_angle": round(self._camera_angle, 2),
                "predicted_x": (
                    None if self._predicted_x is None else round(self._predicted_x, 2)
                ),
                "predicted_x_mm": (
                    None
                    if self._predicted_x is None
                    else round(camera_model_length_to_mm(self._predicted_x), 2)
                ),
            })
            return status

    def wait_for_preview(self, after_sequence, timeout=5):
        return self._preview_frames.wait_for_frame(after_sequence, timeout)

    def close(self):
        self._follow_event.clear()
        self._stop_event.set()
        self._camera_frames.close()
        self._preview_frames.close()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=5)
        with self._lock:
            if self._state != "error":
                self._state = "stopped"

    def _set_state(self, state, error=None):
        with self._lock:
            self._state = state
            self._error = error

    def _set_measurements(
        self,
        servo_angle,
        tilt_servo_angle,
        camera_angle,
        predicted_x,
        bbox_center,
    ):
        with self._lock:
            self._servo_angle = servo_angle
            self._tilt_servo_angle = tilt_servo_angle
            self._camera_angle = camera_angle
            self._predicted_x = predicted_x
            self._bbox_center = bbox_center
            self._state = "following" if self._follow_event.is_set() else "ready"

    def _capture_frames(self, capture):
        try:
            while not self._stop_event.is_set():
                ok, frame = capture.read()
                if self._stop_event.is_set():
                    break
                if not ok:
                    raise RuntimeError("Camera failed to capture a frame")
                self._camera_frames.publish(frame)
        except Exception as error:
            if not self._stop_event.is_set():
                _LOGGER.exception("Camera capture thread failed")
                self._set_state("error", str(error))
                self._stop_event.set()
        finally:
            self._camera_frames.close()

    def _load_models(self):
        from ultralytics import YOLO

        detector_path = (
            _NCNN_MODEL_PATH if _NCNN_MODEL_PATH.is_dir() else _PYTORCH_MODEL_PATH
        )
        if not detector_path.exists():
            raise FileNotFoundError(f"Bottle detector model not found: {detector_path}")
        detector = YOLO(str(detector_path))
        if self.camera_number == 2:
            return detector, None, None
        from camera.camera1_pos_inference import load_models

        saved_models = load_models(_MODEL_DIR)
        random_forest = saved_models["random_forest"]
        feature_columns = random_forest["feature_columns"]
        return detector, random_forest, feature_columns

    def _predict_x(self, bundle, feature_columns, values):
        import pandas as pd

        missing_columns = [
            column for column in feature_columns if column not in values
        ]
        if missing_columns:
            raise ValueError(
                "Random Forest input is missing: " + ", ".join(missing_columns)
            )
        input_data = pd.DataFrame(
            [{column: values[column] for column in feature_columns}],
            columns=feature_columns,
        )
        return float(bundle["model"].predict(input_data)[0])

    def _run(self):
        capture = None
        servo = None
        tilt_servo = None
        try:
            import cv2

            capture = cv2.VideoCapture(self.camera_index)
            if not capture.isOpened():
                raise RuntimeError(
                    f"Could not open camera device {self.camera_index}"
                )
            self._capture_thread = threading.Thread(
                target=self._capture_frames,
                args=(capture,),
                name="bottle-camera-capture",
                daemon=True,
            )
            self._capture_thread.start()

            detector, random_forest, feature_columns = self._load_models()
            channel = (
                self.config.camera_servo_channel
                if self.camera_number == 1
                else self.config.camera2_servo_channel
            )
            servo = self._board.servo(channel)
            tilt_servo = self._board.servo(
                self.config.camera_tilt_servo_channel
                if self.camera_number == 1
                else self.config.camera2_tilt_servo_channel
            )
            for camera_servo in (servo, tilt_servo):
                if camera_servo is None:
                    continue
                camera_servo.set_pulse_width_range(1000, 2000)
                camera_servo.actuation_range = 180
            servo.angle = self._start_angle
            if tilt_servo is not None:
                tilt_servo.angle = _TILT_START_ANGLE
            self._servo_angle = self._start_angle
            self._tilt_servo_angle = _TILT_START_ANGLE
            time.sleep(_SERVO_SETTLE_SECONDS)
            servo.angle = None
            if tilt_servo is not None:
                tilt_servo.angle = None
            frame_sequence = self._camera_frames.sequence
            self._set_state("ready")

            while not self._stop_event.is_set():
                frame, frame_sequence = self._camera_frames.wait_for_frame(
                    frame_sequence,
                    timeout=1,
                )
                if frame is None:
                    if self._camera_frames.closed and not self._stop_event.is_set():
                        raise RuntimeError("Camera capture stopped unexpectedly")
                    continue

                result = detector.predict(
                    source=frame,
                    conf=0.6,
                    classes=[39],
                    verbose=False,
                )[0]
                annotated = result.plot()
                height, width = annotated.shape[:2]
                bbox = self._best_bottle_bbox(result.boxes)
                current_angle = self._servo_angle
                tilt_angle = self._tilt_servo_angle
                previous_angle = self._previous_servo_angle
                direction = self._approach_direction
                predicted_x = None
                bbox_center = None
                bottle_top = None

                if bbox is not None:
                    x1, y1, x2, y2 = bbox
                    bbox_center = ((x1 + x2) / 2, (y1 + y2) / 2)
                    bottle_top = (bbox_center[0], y1)
                    if self.camera_number == 1:
                        feature_values = {
                            "approach_direction": direction,
                            "previous_servo_angle": previous_angle,
                            "servo_angle": current_angle,
                            "bbox_x_center": bbox_center[0],
                            "bbox_y_center": bbox_center[1],
                            "bbox_width": x2 - x1,
                            "bbox_height": y2 - y1,
                            "bbox_area": (x2 - x1) * (y2 - y1),
                            "manual_y": self.config.camera_fixed_y,
                        }
                        predicted_x = self._predict_x(
                            random_forest,
                            feature_columns,
                            feature_values,
                        )

                    if self._follow_event.is_set():
                        next_angle = self._next_servo_angle(
                            current_angle,
                            bbox_center[0],
                            width,
                            self.config.camera_servo_direction if self.camera_number == 1
                            else self.config.camera2_servo_direction,
                        )
                        next_tilt_angle = (
                            self._next_servo_angle(
                                tilt_angle, bottle_top[1], height,
                                self.config.camera_tilt_servo_direction
                                if self.camera_number == 1
                                else self.config.camera2_tilt_servo_direction,
                                _MAX_TILT_STEP_DEGREES if self.camera_number == 1
                                else _MAX_SERVO_STEP_DEGREES,
                            ) if tilt_servo is not None else tilt_angle
                        )
                        pan_moved = next_angle != current_angle
                        tilt_moved = next_tilt_angle != tilt_angle
                        if pan_moved:
                            servo.angle = next_angle
                            self._previous_servo_angle = current_angle
                            self._approach_direction = (
                                (1 if next_angle > current_angle else -1)
                                * self.config.camera_servo_clockwise_angle_sign
                            )
                            self._servo_angle = next_angle
                            current_angle = next_angle
                        if tilt_moved and tilt_servo is not None:
                            tilt_servo.angle = next_tilt_angle
                            self._tilt_servo_angle = next_tilt_angle
                            tilt_angle = next_tilt_angle
                        if pan_moved or tilt_moved:
                            time.sleep(_SERVO_SETTLE_SECONDS)
                            if pan_moved:
                                servo.angle = None
                            if tilt_moved and tilt_servo is not None:
                                tilt_servo.angle = None
                            frame_sequence = self._camera_frames.sequence

                camera_angle = (
                    self._camera_angle_for(current_angle, self._offset_degrees)
                    if self.camera_number == 1 else 0.0
                )
                self._set_measurements(
                    current_angle,
                    tilt_angle,
                    camera_angle,
                    predicted_x,
                    bbox_center,
                )
                if self.camera_number == 1:
                    self._draw_overlay(
                        cv2,
                        annotated,
                        fixed_y=self.config.camera_fixed_y_mm,
                        servo_angle=current_angle,
                        tilt_servo_angle=tilt_angle,
                        camera_angle=camera_angle,
                        predicted_x=(
                            None
                            if predicted_x is None
                            else camera_model_length_to_mm(predicted_x)
                        ),
                        bottle_top=bottle_top,
                    )
                else:
                    self._draw_camera2_overlay(
                        cv2, annotated, current_angle, tilt_angle, bottle_top
                    )
                encoded, jpeg = cv2.imencode(
                    ".jpg",
                    annotated,
                    [int(cv2.IMWRITE_JPEG_QUALITY), 80],
                )
                if not encoded:
                    raise RuntimeError("Could not encode camera preview frame")
                self._preview_frames.publish(jpeg.tobytes())

        except Exception as error:
            if not self._stop_event.is_set():
                _LOGGER.exception("Bottle camera service failed")
                self._set_state("error", str(error))
        finally:
            self._follow_event.clear()
            self._stop_event.set()
            self._camera_frames.close()
            self._preview_frames.close()
            for camera_servo in (servo, tilt_servo):
                if camera_servo is None:
                    continue
                try:
                    camera_servo.angle = None
                except Exception:
                    _LOGGER.exception("Unable to release camera servo signal")
            if capture is not None:
                capture.release()
            if self._capture_thread is not None:
                self._capture_thread.join(timeout=2)
            with self._lock:
                if self._state != "error":
                    self._state = "stopped"

    @staticmethod
    def _best_bottle_bbox(boxes):
        if boxes is None or len(boxes) == 0:
            return None
        best_box = max(boxes, key=lambda box: float(box.conf[0].item()))
        return tuple(float(value) for value in best_box.xyxy[0].tolist())

    @staticmethod
    def _draw_camera2_overlay(cv2, frame, servo_angle, tilt_servo_angle, bottle_top):
        height, width = frame.shape[:2]
        offset_text = "Horizontal offset: unavailable"
        vertical_offset_text = "Vertical offset: unavailable"
        if bottle_top is not None:
            offset = bottle_top[0] - width / 2
            vertical_offset = bottle_top[1] - height / 2
            aligned = (
                abs(offset) <= _CENTER_DEADBAND_PIXELS
                and abs(vertical_offset) <= _CENTER_DEADBAND_PIXELS
            )
            color = (0, 255, 0) if aligned else (0, 0, 255)
            frame_center = (round(width / 2), round(height / 2))
            target = (round(bottle_top[0]), round(bottle_top[1]))
            cv2.line(frame, frame_center, target, color, 2)
            cv2.circle(frame, frame_center, 4, color, -1)
            cv2.circle(frame, target, 4, color, -1)
            offset_text = f"Horizontal offset: {offset:+.1f} px"
            vertical_offset_text = f"Vertical offset: {vertical_offset:+.1f} px"
        lines = (
            f"Servo angle: {servo_angle:.1f} deg",
            f"Tilt servo angle: {tilt_servo_angle:.1f} deg",
            offset_text,
            vertical_offset_text,
        )
        for index, text in enumerate(lines):
            cv2.putText(frame, text, (12, 28 + index * 28), cv2.FONT_HERSHEY_SIMPLEX,
                        0.65, (0, 255, 255), 2, cv2.LINE_AA)

    @staticmethod
    def _draw_overlay(
        cv2,
        frame,
        *,
        fixed_y,
        servo_angle,
        tilt_servo_angle,
        camera_angle,
        predicted_x,
        bottle_top,
    ):
        height, width = frame.shape[:2]
        offset_text = "Horizontal offset: unavailable"
        vertical_offset_text = "Vertical offset: unavailable"
        if bottle_top is not None:
            offset = bottle_top[0] - width / 2
            vertical_offset = bottle_top[1] - height / 2
            aligned = (
                abs(offset) <= _CENTER_DEADBAND_PIXELS
                and abs(vertical_offset) <= _CENTER_DEADBAND_PIXELS
            )
            color = (0, 255, 0) if aligned else (0, 0, 255)
            frame_center = (round(width / 2), round(height / 2))
            target = (round(bottle_top[0]), round(bottle_top[1]))
            cv2.line(frame, frame_center, target, color, 2)
            cv2.circle(frame, frame_center, 4, color, -1)
            cv2.circle(frame, target, 4, color, -1)
            offset_text = f"Horizontal offset: {offset:+.1f} px"
            vertical_offset_text = f"Vertical offset: {vertical_offset:+.1f} px"
        lines = (
            f"Y position: {fixed_y:.1f} mm",
            f"Servo angle: {servo_angle:.1f} deg",
            f"Tilt servo angle: {tilt_servo_angle:.1f} deg",
            f"Camera angle: {camera_angle:.1f} deg",
            "Predicted X: unavailable"
            if predicted_x is None
            else f"Predicted X: {predicted_x:.1f} mm",
            offset_text,
            vertical_offset_text,
        )
        for index, text in enumerate(lines):
            cv2.putText(
                frame,
                text,
                (12, 28 + index * 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (0, 255, 255),
                2,
                cv2.LINE_AA,
            )
