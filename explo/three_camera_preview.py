"""Show up to three V4L2 cameras and their information in a browser."""

import argparse
from contextlib import ExitStack
from html import escape
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import queue
import subprocess
import threading

if __package__:
    from .camera_preview import LatestFrameBuffer, make_stream_handler
else:
    from camera_preview import LatestFrameBuffer, make_stream_handler


def device_info(path):
    try:
        result = subprocess.run(
            ["v4l2-ctl", "--device", str(path), "--info"],
            capture_output=True,
            text=True,
            check=True,
            timeout=5,
        )
    except (OSError, subprocess.SubprocessError) as error:
        raise RuntimeError(f"Could not inspect {path}: {error}") from error

    fields = {}
    capabilities = []
    in_device_caps = False
    for line in result.stdout.splitlines():
        stripped = line.strip()
        if stripped.startswith("Device Caps"):
            in_device_caps = True
        elif in_device_caps and line.startswith("\t\t"):
            capabilities.append(stripped)
        elif in_device_caps:
            in_device_caps = False
        if ":" in stripped:
            key, value = stripped.split(":", 1)
            fields.setdefault(key.strip(), value.strip())
    return {
        "path": str(path),
        "name": fields.get("Card type", "Unknown"),
        "driver": fields.get("Driver name", "Unknown"),
        "bus": fields.get("Bus info", "Unknown"),
        "serial": fields.get("Serial") or "Not reported",
        "capture": any(cap in ("Video Capture", "Video Capture Multiplanar")
                       for cap in capabilities),
    }


def discover_cameras():
    devices = sorted(Path("/dev").glob("video[0-9]*"),
                     key=lambda path: int(path.name[5:]))
    cameras = []
    for path in devices:
        info = device_info(path)
        if info["capture"] and info["driver"] not in (
            "bcm2835-isp", "bcm2835-codec", "rpivid"
        ):
            cameras.append(info)
    return cameras


def make_handler(cameras):
    streams = {
        f"/camera/{index}.mjpg": make_stream_handler(camera["buffer"])
        for index, camera in enumerate(cameras, start=1)
    }
    cards = []
    for index, camera in enumerate(cameras, start=1):
        info = camera["info"]
        details = (
            ("Device", info["path"]), ("Name", info["name"]),
            ("Driver", info["driver"]), ("Bus", info["bus"]),
            ("Serial", info["serial"]), ("Resolution", info["resolution"]),
            ("Nominal FPS", info["fps"]), ("Pixel format", info["format"]),
        )
        rows = "".join(
            f"<dt>{escape(label)}</dt><dd>{escape(str(value))}</dd>"
            for label, value in details
        )
        cards.append(
            f"<section><h2>Camera {index}</h2>"
            f"<img src='/camera/{index}.mjpg' alt='Camera {index} live stream'>"
            f"<dl>{rows}</dl></section>"
        )
    warning = ""
    if len(cameras) < 3:
        warning = f"<p>Only {len(cameras)} of 3 cameras detected.</p>"
    body = (
        "<!doctype html><html><head><meta charset='utf-8'>"
        "<meta name='viewport' content='width=device-width, initial-scale=1'>"
        "<title>Camera previews</title><style>"
        "body{font-family:sans-serif;margin:1rem}main{display:grid;"
        "grid-template-columns:repeat(auto-fit,minmax(min(100%,320px),1fr));"
        "gap:1rem}img{width:100%;height:auto}dl{display:grid;"
        "grid-template-columns:max-content 1fr;gap:.3rem .8rem}"
        "dt{font-weight:bold}dd{margin:0;overflow-wrap:anywhere}</style>"
        f"</head><body><h1>Camera previews</h1>{warning}<main>"
        + "".join(cards) + "</main></body></html>"
    ).encode("utf-8")

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
            elif self.path in streams:
                stream_handler = streams[self.path]
                self.path = "/stream.mjpg"
                stream_handler.do_GET(self)
            else:
                self.send_error(404)

        def log_message(self, format_string, *args):
            return

    return Handler


def open_camera(cv2, info, width, height):
    capture = cv2.VideoCapture(info["path"], cv2.CAP_V4L2)
    if not capture.isOpened():
        capture.release()
        raise RuntimeError(f"Could not open {info['path']}; check permissions and camera use")
    try:
        capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        actual_width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
        fps = capture.get(cv2.CAP_PROP_FPS)
        fourcc = int(capture.get(cv2.CAP_PROP_FOURCC))
        info = dict(info, resolution=f"{actual_width} x {actual_height}",
                    fps=f"{fps:g}" if fps > 0 else "Not reported",
                    format="".join(chr((fourcc >> (8 * i)) & 0xFF)
                                   for i in range(4)).strip("\x00") or "Not reported")
        return capture, info
    except Exception:
        capture.release()
        raise


def serve(cameras, cv2, port):
    stop = threading.Event()
    errors = queue.Queue()
    threads = []
    server = ThreadingHTTPServer(("127.0.0.1", port), make_handler(cameras))

    def capture_frames(camera):
        try:
            while not stop.is_set():
                ok, frame = camera["capture"].read()
                if not ok:
                    raise RuntimeError("camera stopped returning frames")
                encoded, jpeg = cv2.imencode(".jpg", frame)
                if not encoded:
                    raise RuntimeError("could not encode frame as JPEG")
                camera["buffer"].publish(jpeg.tobytes())
        except Exception as error:
            if not stop.is_set():
                errors.put((camera["info"]["path"], error))
        finally:
            camera["buffer"].close()

    server_thread = threading.Thread(target=server.serve_forever, daemon=True)
    try:
        server_thread.start()
        for camera in cameras:
            thread = threading.Thread(target=capture_frames, args=(camera,), daemon=True)
            thread.start()
            threads.append(thread)
        print(f"Camera previews: http://127.0.0.1:{server.server_port}/", flush=True)
        print("Press Ctrl+C to stop.", flush=True)
        while True:
            try:
                path, error = errors.get(timeout=0.2)
            except queue.Empty:
                continue
            raise RuntimeError(f"{path}: {error}") from error
    except KeyboardInterrupt:
        print("\nStopping camera previews.")
    finally:
        stop.set()
        for camera in cameras:
            camera["buffer"].close()
        server.shutdown()
        server.server_close()
        server_thread.join()
        for thread in threads:
            thread.join(timeout=2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--devices", nargs=3, metavar="DEVICE",
                        help="Three explicit V4L2 device paths")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--port", type=int, default=8081)
    args = parser.parse_args()
    if args.width <= 0 or args.height <= 0:
        parser.error("--width and --height must be positive")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    if args.devices and len({str(Path(path).resolve()) for path in args.devices}) != 3:
        parser.error("--devices must identify three distinct devices")

    try:
        import cv2
    except ImportError as error:
        raise RuntimeError("OpenCV is required; install python3-opencv on the Pi") from error

    infos = ([device_info(path) for path in args.devices]
             if args.devices else discover_cameras()[:3])
    if not infos:
        raise RuntimeError("No V4L2 capture cameras detected")
    if any(not info["capture"] for info in infos):
        raise RuntimeError("Each selected device must support video capture")
    if len(infos) < 3:
        print(f"Warning: only {len(infos)} of 3 cameras detected.", flush=True)

    with ExitStack() as stack:
        cameras = []
        for info in infos:
            capture, info = open_camera(cv2, info, args.width, args.height)
            stack.callback(capture.release)
            cameras.append({"capture": capture, "info": info, "buffer": LatestFrameBuffer()})
            print(f"{info['path']}: {info['name']} ({info['bus']}), "
                  f"{info['resolution']}, {info['fps']} FPS, {info['format']}", flush=True)
        serve(cameras, cv2, args.port)


if __name__ == "__main__":
    main()
