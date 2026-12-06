from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
from pathlib import Path
from runpy import run_path
import threading


_script = run_path(
    str(Path(__file__).resolve().parents[1] / "explo" / "camera_preview.py")
)
LatestFrameBuffer = _script["LatestFrameBuffer"]
make_stream_handler = _script["make_stream_handler"]
select_csi_camera_index = _script["select_csi_camera_index"]


def test_camera_selection_prefers_csi_camera_over_usb():
    cameras = [
        {"Model": "HD Pro Webcam C920", "Id": "/usb/046d:08e5"},
        {"Model": "imx708", "Id": "/base/i2c/imx708@1a"},
    ]

    assert select_csi_camera_index(cameras) == 1
    assert select_csi_camera_index(cameras, requested_index=0) == 0


def test_camera_selection_reports_when_only_usb_camera_is_detected():
    cameras = [{"Model": "HD Pro Webcam C920", "Id": "/usb/046d:08e5"}]

    try:
        select_csi_camera_index(cameras)
    except RuntimeError as error:
        assert "No CSI/ribbon camera" in str(error)
    else:
        raise AssertionError("Expected missing CSI camera to be reported")


def start_preview_server(frame_buffer):
    server = ThreadingHTTPServer(
        ("127.0.0.1", 0),
        make_stream_handler(frame_buffer),
    )
    server_thread = threading.Thread(target=server.serve_forever, daemon=True)
    server_thread.start()
    return server, server_thread


def test_preview_root_page_embeds_mjpeg_stream():
    frame_buffer = LatestFrameBuffer()
    server, server_thread = start_preview_server(frame_buffer)
    connection = HTTPConnection("127.0.0.1", server.server_port, timeout=2)
    try:
        connection.request("GET", "/")
        response = connection.getresponse()

        assert response.status == 200
        assert "<img src='/stream.mjpg'" in response.read().decode("utf-8")
    finally:
        connection.close()
        frame_buffer.close()
        server.shutdown()
        server.server_close()
        server_thread.join()


def test_preview_stream_serves_published_jpeg_frame():
    frame_buffer = LatestFrameBuffer()
    frame_buffer.publish(b"fake-jpeg-frame")
    server, server_thread = start_preview_server(frame_buffer)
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
