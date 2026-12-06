"""Show a live preview from a Raspberry Pi CSI camera."""

import argparse
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer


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


def make_stream_handler(frame_buffer):
    class CameraStreamHandler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path in ("/", "/index.html"):
                body = (
                    "<!doctype html><html><head><meta charset='utf-8'>"
                    "<meta name='viewport' content='width=device-width, initial-scale=1'>"
                    "<title>Raspberry Pi Camera</title></head><body>"
                    "<h1>Raspberry Pi Camera</h1>"
                    "<img src='/stream.mjpg' alt='Live camera stream' "
                    "style='display:block;width:100%;height:auto;max-width:1280px'>"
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

        def log_message(self, format_string, *args):
            return

    return CameraStreamHandler


def serve_preview(read_frame, close_camera, cv2, host, port):
    frame_buffer = LatestFrameBuffer()
    stop_event = threading.Event()
    capture_errors = []

    def capture_frames():
        try:
            while not stop_event.is_set():
                frame = read_frame()
                encoded, jpeg = cv2.imencode(".jpg", frame)
                if not encoded:
                    raise RuntimeError("Could not encode camera frame as JPEG")
                frame_buffer.publish(jpeg.tobytes())
        except Exception as error:
            if not stop_event.is_set():
                capture_errors.append(error)
        finally:
            frame_buffer.close()

    server = ThreadingHTTPServer((host, port), make_stream_handler(frame_buffer))
    capture_thread = threading.Thread(
        target=capture_frames,
        name="camera-preview-capture",
        daemon=True,
    )
    server_thread = threading.Thread(
        target=server.serve_forever,
        name="camera-preview-http",
        daemon=True,
    )
    capture_thread.start()
    server_thread.start()

    address = "127.0.0.1" if host in ("0.0.0.0", "") else host
    print(f"Camera preview: http://{address}:{server.server_port}/")
    if host in ("0.0.0.0", ""):
        print("For another computer, use the Raspberry Pi's LAN IP address.")
    print("Press Ctrl+C to stop the camera preview.")

    try:
        while not stop_event.wait(0.1):
            if capture_errors:
                raise RuntimeError(f"Camera capture failed: {capture_errors[0]}")
            if frame_buffer.closed:
                raise RuntimeError("Camera capture stopped unexpectedly")
    except KeyboardInterrupt:
        print("Stopping camera preview.")
    finally:
        stop_event.set()
        frame_buffer.close()
        server.shutdown()
        server.server_close()
        server_thread.join(timeout=2)
        close_camera()
        capture_thread.join(timeout=2)


def select_csi_camera_index(camera_info, requested_index=None):
    if requested_index is not None:
        if not 0 <= requested_index < len(camera_info):
            raise ValueError(
                f"Picamera2 index {requested_index} is out of range; "
                f"{len(camera_info)} camera(s) detected"
            )
        return requested_index

    for index, info in enumerate(camera_info):
        identity = f"{info.get('Model', '')} {info.get('Id', '')}".lower()
        if "usb" not in identity and "uvc" not in identity:
            return index

    detected = "; ".join(
        f"{index}: {info.get('Model', 'unknown')} ({info.get('Id', 'no ID')})"
        for index, info in enumerate(camera_info)
    )
    if not detected:
        detected = "no cameras"
    raise RuntimeError(
        "No CSI/ribbon camera was detected by Picamera2. "
        f"Detected: {detected}. Check that the ribbon is seated correctly and "
        "that the CSI camera is enabled. Use --backend opencv only to select a "
        "USB/V4L2 camera intentionally."
    )


def preview_picamera2(cv2, width, height, host, port, requested_index=None):
    try:
        from picamera2 import Picamera2
    except ImportError as error:
        raise RuntimeError(
            "Picamera2 is unavailable. Install the Raspberry Pi OS package "
            "python3-picamera2, or select --backend opencv for a V4L2 camera."
        ) from error

    camera_info = Picamera2.global_camera_info()
    camera_index = select_csi_camera_index(camera_info, requested_index)
    camera = Picamera2(camera_num=camera_index)
    selected_camera = camera_info[camera_index]
    print(
        f"Using Picamera2 camera {camera_index}: "
        f"{selected_camera.get('Model', 'unknown')} "
        f"({selected_camera.get('Id', 'no ID')})"
    )
    configuration = camera.create_preview_configuration(
        main={"size": (width, height), "format": "RGB888"}
    )
    camera.configure(configuration)

    camera.start()
    time.sleep(0.5)

    def close_camera():
        camera.stop()
        camera.close()

    serve_preview(
        lambda: cv2.cvtColor(camera.capture_array("main"), cv2.COLOR_RGB2BGR),
        close_camera,
        cv2,
        host,
        port,
    )


def preview_opencv(cv2, camera_index, width, height, host, port):
    capture = cv2.VideoCapture(camera_index, cv2.CAP_V4L2)
    if not capture.isOpened():
        capture.release()
        raise RuntimeError(
            f"Could not open V4L2 camera index {camera_index}. "
            "For a CSI camera, use the Picamera2 backend."
        )

    capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    def read_frame():
        ok, frame = capture.read()
        if not ok:
            raise RuntimeError("Camera stopped returning frames")
        return frame

    def close_camera():
        capture.release()

    serve_preview(read_frame, close_camera, cv2, host, port)


def main():
    import cv2

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--backend",
        choices=("auto", "picamera2", "opencv"),
        default="auto",
        help="Camera API to use (default: auto-select CSI with Picamera2)",
    )
    parser.add_argument(
        "--picamera2-index",
        type=int,
        default=None,
        help="Explicit Picamera2 index; by default the first non-USB CSI camera is selected",
    )
    parser.add_argument(
        "--camera-index",
        type=int,
        default=0,
        help="V4L2 camera index when using the opencv backend (default: 0)",
    )
    parser.add_argument("--width", type=int, default=1280, help="Preview width")
    parser.add_argument("--height", type=int, default=720, help="Preview height")
    parser.add_argument(
        "--host",
        default="127.0.0.1",
        help="HTTP bind address; use 0.0.0.0 for LAN access (default: loopback)",
    )
    parser.add_argument("--port", type=int, default=8081, help="HTTP port")
    args = parser.parse_args()

    if args.width <= 0 or args.height <= 0:
        parser.error("--width and --height must be positive")
    if args.camera_index < 0:
        parser.error("--camera-index must be non-negative")
    if args.picamera2_index is not None and args.picamera2_index < 0:
        parser.error("--picamera2-index must be non-negative")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")

    if args.backend == "opencv":
        preview_opencv(
            cv2, args.camera_index, args.width, args.height, args.host, args.port
        )
    else:
        preview_picamera2(
            cv2,
            args.width,
            args.height,
            args.host,
            args.port,
            args.picamera2_index,
        )


if __name__ == "__main__":
    main()
