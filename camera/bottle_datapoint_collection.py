import argparse
import csv
import json
import math
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs


CAMERA_SERVO_CHANNEL = int(os.environ.get("CAMERA_SERVO_CHANNEL", "15"))
CAMERA_SERVO_DIRECTION = int(os.environ.get("CAMERA_SERVO_DIRECTION", "1"))
SERVO_CLOCKWISE_ANGLE_SIGN = int(
    os.environ.get("SERVO_CLOCKWISE_ANGLE_SIGN", "1")
)
CAMERA_SERVO_MIN_PULSE_US = int(
    os.environ.get("CAMERA_SERVO_MIN_PULSE_US", "1000")
)
CAMERA_SERVO_MAX_PULSE_US = int(
    os.environ.get("CAMERA_SERVO_MAX_PULSE_US", "2000")
)
SERVO_MIN_ANGLE = 5
SERVO_MAX_ANGLE = 175
SERVO_START_ANGLE = 30
CENTER_DEADBAND_PIXELS = 2
MAX_SERVO_STEP_DEGREES = 50
FRAME_INTERVAL_SECONDS = 0.1
CAMERA_SERVO_SETTLE_SECONDS = float(
    os.environ.get("CAMERA_SERVO_SETTLE_SECONDS", "1.0")
)
PYTORCH_MODEL_PATH = "yolo26n.pt"
NCNN_MODEL_PATH = "yolo26n_ncnn_model"
DATAPOINT_CSV_PATH = Path(
    os.environ.get(
        "BOTTLE_DATAPOINTS_CSV",
        str(Path(__file__).with_name("bottle_datapoints.csv")),
    )
)


class LatestFrameBuffer:
    def __init__(self):
        self._condition = threading.Condition()
        self._frame = None
        self._sequence = 0
        self._closed = False

    @property
    def closed(self):
        with self._condition:
            return self._closed

    @property
    def sequence(self):
        with self._condition:
            return self._sequence

    def publish(self, frame):
        with self._condition:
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


class NoStableDetectionError(RuntimeError):
    pass


class DataPointLogger:
    fieldnames = (
        "id",
        "timestamp",
        "approach_direction",
        "previous_servo_angle",
        "servo_angle",
        "bbox_x_center",
        "bbox_y_center",
        "bbox_width",
        "bbox_height",
        "bbox_area",
        "manual_x",
        "manual_y",
    )

    def __init__(self, csv_path, start_angle):
        self.csv_path = Path(csv_path)
        self._lock = threading.Lock()
        self._latest_detection = None
        self._previous_saved_angle = float(start_angle)
        self._last_motion_direction = 1
        self._next_id = 1
        self._load_existing_data()

    def _load_existing_data(self):
        if not self.csv_path.exists() or self.csv_path.stat().st_size == 0:
            return

        with self.csv_path.open(newline="", encoding="utf-8") as csv_file:
            for row in csv.DictReader(csv_file):
                try:
                    self._next_id = max(self._next_id, int(row["id"]) + 1)
                    self._previous_saved_angle = float(row["servo_angle"])
                    direction = int(row["approach_direction"])
                    if direction in (-1, 1):
                        self._last_motion_direction = direction
                except (KeyError, TypeError, ValueError):
                    continue

    def set_detection(self, bbox, servo_angle):
        with self._lock:
            if bbox is None:
                self._latest_detection = None
            else:
                self._latest_detection = (tuple(bbox), float(servo_angle))

    def note_servo_motion(self, previous_angle, current_angle):
        angle_delta = current_angle - previous_angle
        with self._lock:
            if angle_delta:
                self._last_motion_direction = (
                    (1 if angle_delta > 0 else -1)
                    * SERVO_CLOCKWISE_ANGLE_SIGN
                )
            self._latest_detection = None

    def save(self, manual_x, manual_y):
        try:
            manual_x = float(manual_x)
            manual_y = float(manual_y)
        except (TypeError, ValueError) as error:
            raise ValueError("Manual X and Y must be numbers") from error
        if not math.isfinite(manual_x) or not math.isfinite(manual_y):
            raise ValueError("Manual X and Y must be finite numbers")

        with self._lock:
            if self._latest_detection is None:
                raise NoStableDetectionError(
                    "Wait for a stable bottle detection before saving"
                )

            bbox, servo_angle = self._latest_detection
            previous_angle = self._previous_saved_angle
            angle_delta = servo_angle - previous_angle
            if angle_delta:
                approach_direction = (
                    (1 if angle_delta > 0 else -1)
                    * SERVO_CLOCKWISE_ANGLE_SIGN
                )
            else:
                approach_direction = self._last_motion_direction

            x1, y1, x2, y2 = bbox
            bbox_width = x2 - x1
            bbox_height = y2 - y1
            row = {
                "id": self._next_id,
                "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                "approach_direction": approach_direction,
                "previous_servo_angle": round(previous_angle, 3),
                "servo_angle": round(servo_angle, 3),
                "bbox_x_center": round((x1 + x2) / 2, 2),
                "bbox_y_center": round((y1 + y2) / 2, 2),
                "bbox_width": round(bbox_width, 2),
                "bbox_height": round(bbox_height, 2),
                "bbox_area": round(bbox_width * bbox_height, 2),
                "manual_x": manual_x,
                "manual_y": manual_y,
            }

            self.csv_path.parent.mkdir(parents=True, exist_ok=True)
            needs_header = (
                not self.csv_path.exists() or self.csv_path.stat().st_size == 0
            )
            with self.csv_path.open("a", newline="", encoding="utf-8") as csv_file:
                writer = csv.DictWriter(csv_file, fieldnames=self.fieldnames)
                if needs_header:
                    writer.writeheader()
                writer.writerow(row)

            self._previous_saved_angle = servo_angle
            self._next_id += 1
            print(
                f"Saved datapoint #{row['id']}: "
                f"approach_direction={approach_direction:+d}, "
                f"previous_servo_angle={previous_angle:.1f}, "
                f"servo_angle={servo_angle:.1f}, "
                f"bbox_center=({row['bbox_x_center']:.1f}, "
                f"{row['bbox_y_center']:.1f}), "
                f"bbox_size=({bbox_width:.1f}, {bbox_height:.1f}), "
                f"manual_xy=({manual_x}, {manual_y})"
            )
            return row


def capture_latest_frames(capture, frame_buffer, stop_event):
    try:
        while not stop_event.is_set():
            ret, frame = capture.read()
            if stop_event.is_set() or not ret:
                break
            frame_buffer.publish(frame)
    finally:
        frame_buffer.close()


def make_stream_handler(frame_buffer, tracking_event=None, datapoint_logger=None):
    class CameraStreamHandler(BaseHTTPRequestHandler):
        def _send_json(self, status, payload):
            body = json.dumps(payload).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                body = (
                    "<!doctype html><html><head><meta name='viewport' "
                    "content='width=device-width, initial-scale=1'>"
                    "<title>Bottle datapoints</title><style>"
                    "body{font:16px sans-serif;max-width:900px;margin:24px auto;"
                    "padding:0 16px;background:#f4f6f5;color:#182321}"
                    "img{display:block;width:100%;height:auto;background:#111}"
                    ".controls{display:flex;flex-wrap:wrap;gap:12px;"
                    "align-items:end;margin-top:16px}"
                    "label{display:grid;gap:5px}input,button{font:inherit;"
                    "padding:9px 12px}button{cursor:pointer}"
                    "#status{min-height:1.5em}</style></head><body>"
                    "<h1>Bottle datapoints</h1>"
                    "<img src='/stream.mjpg' alt='Live camera stream'>"
                    "<div class='controls'><button id='go' type='button'>GO</button>"
                    "<form id='save' class='controls'>"
                    "<label>Manual X<input name='manual_x' type='number' "
                    "step='any' required></label>"
                    "<label>Manual Y<input name='manual_y' type='number' "
                    "step='any' required></label>"
                    "<button type='submit'>Save datapoint</button></form></div>"
                    "<p id='status' role='status'></p>"
                    "<script>const status=document.querySelector('#status');"
                    "document.querySelector('#go').onclick=async()=>{"
                    "const r=await fetch('/go',{method:'POST'});"
                    "const d=await r.json();status.textContent=d.message;};"
                    "document.querySelector('#save').onsubmit=async e=>{"
                    "e.preventDefault();const r=await fetch('/save',{method:'POST',"
                    "headers:{'Content-Type':'application/x-www-form-urlencoded'},"
                    "body:new URLSearchParams(new FormData(e.target))});"
                    "const d=await r.json();status.textContent=r.ok?"
                    "`Saved datapoint #${d.id}`:d.message;};</script>"
                    "</body></html>"
                ).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
                return

            if self.path != "/stream.mjpg":
                self.send_error(404)
                return

            self.send_response(200)
            self.send_header(
                "Content-Type", "multipart/x-mixed-replace; boundary=frame"
            )
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
            self.end_headers()

            sequence = 0
            while not frame_buffer.closed:
                frame, sequence = frame_buffer.wait_for_frame(sequence)
                if frame is None:
                    continue
                try:
                    self.wfile.write(
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        + f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii")
                        + frame
                        + b"\r\n"
                    )
                    self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError):
                    break

        def do_POST(self):
            if self.path == "/go":
                if tracking_event is None:
                    self._send_json(503, {"message": "Tracking is unavailable"})
                    return
                tracking_event.set()
                self._send_json(200, {"message": "Bottle tracking started"})
                return

            if self.path != "/save":
                self.send_error(404)
                return
            if datapoint_logger is None:
                self._send_json(503, {"message": "Datapoint logging is unavailable"})
                return

            content_length = int(self.headers.get("Content-Length", "0"))
            form = parse_qs(self.rfile.read(content_length).decode("utf-8"))
            try:
                manual_x = form["manual_x"][0]
                manual_y = form["manual_y"][0]
                row = datapoint_logger.save(manual_x, manual_y)
            except KeyError:
                self._send_json(400, {"message": "Manual X and Y are required"})
            except ValueError as error:
                self._send_json(400, {"message": str(error)})
            except NoStableDetectionError as error:
                self._send_json(409, {"message": str(error)})
            except OSError as error:
                self._send_json(500, {"message": f"Could not write CSV: {error}"})
            else:
                self._send_json(200, {"id": row["id"]})

        def log_message(self, format_string, *args):
            return

    return CameraStreamHandler


def compute_servo_angle(
    current_angle,
    bottle_center_x,
    frame_center_x,
    frame_width,
    direction=CAMERA_SERVO_DIRECTION,
):
    if direction not in (-1, 1):
        raise ValueError("Camera servo direction must be 1 or -1")
    if frame_width <= 0:
        raise ValueError("Frame width must be positive")

    error = bottle_center_x - frame_center_x
    if abs(error) <= CENTER_DEADBAND_PIXELS:
        return current_angle

    proportional_step = round(
        abs(error) / (frame_width / 2) * MAX_SERVO_STEP_DEGREES
    )
    step = max(1, min(MAX_SERVO_STEP_DEGREES, proportional_step))
    angle_direction = direction if error > 0 else -direction
    return max(
        SERVO_MIN_ANGLE,
        min(SERVO_MAX_ANGLE, current_angle + angle_direction * step),
    )


def get_bottle_center(boxes):
    bbox = get_bottle_bbox(boxes)
    if bbox is None:
        return None
    x1, y1, x2, y2 = bbox
    return round((x1 + x2) / 2), round((y1 + y2) / 2)


def get_bottle_bbox(boxes):
    if boxes is None or len(boxes) == 0:
        return None

    best_box = max(boxes, key=lambda box: float(box.conf[0].item()))
    return tuple(float(value) for value in best_box.xyxy[0].tolist())


def wait_for_frame_interval(frame_started_at):
    remaining = FRAME_INTERVAL_SECONDS - (time.monotonic() - frame_started_at)
    if remaining > 0:
        time.sleep(remaining)


def wait_for_servo_motion(settle_seconds=CAMERA_SERVO_SETTLE_SECONDS):
    time.sleep(settle_seconds)


def settle_and_release_camera_servo(servo):
    wait_for_servo_motion()
    servo.angle = None


def configure_camera_servo(servo):
    servo.set_pulse_width_range(
        CAMERA_SERVO_MIN_PULSE_US,
        CAMERA_SERVO_MAX_PULSE_US,
    )
    servo.actuation_range = 180


def load_detection_model(yolo_factory, has_cuda, ncnn_model_path=NCNN_MODEL_PATH):
    if os.path.isdir(ncnn_model_path):
        print(f"Using NCNN model: {ncnn_model_path}")
        return yolo_factory(ncnn_model_path)

    print(f"NCNN model not found; using PyTorch model: {PYTORCH_MODEL_PATH}")
    model = yolo_factory(PYTORCH_MODEL_PATH)
    model.to("cuda" if has_cuda else "cpu")
    return model


def main():
    import cv2
    import torch
    from adafruit_servokit import ServoKit
    from ultralytics import YOLO

    parser = argparse.ArgumentParser(description="Detect and center a bottle.")
    parser.add_argument(
        "--port",
        type=int,
        default=int(os.environ.get("CAMERA_STREAM_PORT", "8080")),
        help="Local port for the browser video stream (default: 8080)",
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="Disable the local OpenCV window (useful when connected over SSH)",
    )
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")

    if not 0 <= CAMERA_SERVO_CHANNEL <= 15:
        raise ValueError("CAMERA_SERVO_CHANNEL must be between 0 and 15")
    if CAMERA_SERVO_DIRECTION not in (-1, 1):
        raise ValueError("CAMERA_SERVO_DIRECTION must be 1 or -1")
    if SERVO_CLOCKWISE_ANGLE_SIGN not in (-1, 1):
        raise ValueError("SERVO_CLOCKWISE_ANGLE_SIGN must be 1 or -1")
    if CAMERA_SERVO_SETTLE_SECONDS <= 0:
        raise ValueError("CAMERA_SERVO_SETTLE_SECONDS must be positive")

    has_cuda = torch.cuda.is_available()
    print("CUDA available:", has_cuda)
    if has_cuda:
        print("GPU:", torch.cuda.get_device_name(0))

    model = load_detection_model(YOLO, has_cuda)

    cap = cv2.VideoCapture(0)
    kit = None
    frame_buffer = LatestFrameBuffer()
    camera_frames = LatestFrameBuffer()
    tracking_event = threading.Event()
    datapoint_logger = DataPointLogger(DATAPOINT_CSV_PATH, SERVO_START_ANGLE)
    capture_stop_event = threading.Event()
    capture_thread = None
    server = None
    server_thread = None
    server_started = False
    try:
        if not cap.isOpened():
            raise RuntimeError(
                "Could not open camera at index 0; check that it is connected, "
                "not in use by another process, and accessible."
            )

        capture_thread = threading.Thread(
            target=capture_latest_frames,
            args=(cap, camera_frames, capture_stop_event),
            name="camera-capture",
            daemon=True,
        )
        capture_thread.start()

        kit = ServoKit(channels=16)
        servo = kit.servo[CAMERA_SERVO_CHANNEL]
        configure_camera_servo(servo)
        current_angle = SERVO_START_ANGLE
        servo.angle = current_angle
        settle_and_release_camera_servo(servo)
        #sys.exit()

        server = ThreadingHTTPServer(
            ("127.0.0.1", args.port),
            make_stream_handler(frame_buffer, tracking_event, datapoint_logger),
        )
        server_thread = threading.Thread(
            target=server.serve_forever,
            name="camera-stream-server",
            daemon=True,
        )
        server_thread.start()
        server_started = True
        print(f"Camera stream: http://127.0.0.1:{args.port}/")

        frame_sequence = camera_frames.sequence
        while True:
            frame_started_at = time.monotonic()
            frame, frame_sequence = camera_frames.wait_for_frame(frame_sequence)
            if frame is None:
                raise RuntimeError("Failed to grab frame from webcam")

            inference_started_at = time.perf_counter()
            result = model.predict(
                source=frame, conf=0.6, classes=[39], verbose=False
            )[0]
            inference_seconds = time.perf_counter() - inference_started_at
            print(f"Inference time: {inference_seconds:.3f} seconds")
            annotated_frame = result.plot()
            height, width = annotated_frame.shape[:2]
            frame_center_x = width // 2
            frame_center_y = height // 2

            cv2.line(
                annotated_frame,
                (frame_center_x, 0),
                (frame_center_x, height),
                (255, 255, 0),
                1,
            )
            cv2.drawMarker(
                annotated_frame,
                (frame_center_x, frame_center_y),
                (255, 255, 0),
                cv2.MARKER_CROSS,
                18,
                2,
            )

            bottle_bbox = get_bottle_bbox(result.boxes)
            bottle_center = get_bottle_center(result.boxes)
            if bottle_center is not None:
                bottle_center_x, bottle_center_y = bottle_center
                cv2.line(
                    annotated_frame,
                    (frame_center_x, frame_center_y),
                    (bottle_center_x, bottle_center_y),
                    (0, 255, 255),
                    2,
                )
                cv2.drawMarker(
                    annotated_frame,
                    bottle_center,
                    (0, 0, 255),
                    cv2.MARKER_CROSS,
                    18,
                    2,
                )

                next_angle = current_angle
                if tracking_event.is_set():
                    next_angle = compute_servo_angle(
                        current_angle,
                        bottle_center_x,
                        frame_center_x,
                        width,
                    )
                if tracking_event.is_set() and next_angle != current_angle:
                    previous_angle = current_angle
                    datapoint_logger.note_servo_motion(previous_angle, next_angle)
                    servo.angle = next_angle
                    current_angle = next_angle
                    print(
                        f"Camera servo angle: {previous_angle:.0f} -> "
                        f"{current_angle:.0f} degrees"
                    )
                    settle_and_release_camera_servo(servo)
                    frame_sequence = camera_frames.sequence
                else:
                    datapoint_logger.set_detection(bottle_bbox, current_angle)

                cv2.putText(
                    annotated_frame,
                    f"Bottle center: ({bottle_center_x}, {bottle_center_y})",
                    (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 0, 255),
                    2,
                )
            else:
                datapoint_logger.set_detection(None, current_angle)
                cv2.putText(
                    annotated_frame,
                    "No bottle detected",
                    (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 0, 255),
                    2,
                )

            cv2.putText(
                annotated_frame,
                f"Servo angle: {current_angle:.0f}",
                (10, 60),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (255, 255, 255),
                2,
            )

            encoded, jpeg = cv2.imencode(
                ".jpg",
                annotated_frame,
                [int(cv2.IMWRITE_JPEG_QUALITY), 80],
            )
            if not encoded:
                raise RuntimeError("Could not encode camera frame as JPEG")
            frame_buffer.publish(jpeg.tobytes())

            if not args.headless:
                cv2.imshow("YOLO Bottle Alignment", annotated_frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
            wait_for_frame_interval(frame_started_at)
    finally:
        frame_buffer.close()
        capture_stop_event.set()
        camera_frames.close()
        if server is not None:
            if server_started:
                server.shutdown()
                server_thread.join()
            server.server_close()
        cap.release()
        if capture_thread is not None:
            capture_thread.join(timeout=1)
        if not args.headless:
            cv2.destroyAllWindows()
        if kit is not None:
            kit._pca.deinit()


if __name__ == "__main__":
    main()
