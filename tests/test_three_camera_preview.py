from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
from types import SimpleNamespace
import threading

from explo import three_camera_preview as preview


def test_device_info_uses_device_caps_not_shared_capabilities(monkeypatch):
    output = """Driver Info:
    Driver name      : uvcvideo
    Card type        : Webcam
    Bus info         : usb-test
    Capabilities     : 0x84a00001
        Video Capture
        Metadata Capture
    Device Caps      : 0x04a00000
        Metadata Capture
Media Driver Info:
    Serial           : example
"""
    monkeypatch.setattr(
        preview.subprocess, "run",
        lambda *args, **kwargs: SimpleNamespace(stdout=output),
    )
    info = preview.device_info("/dev/video2")
    assert not info["capture"]
    assert info["serial"] == "example"


def test_discovery_skips_metadata_and_isp_nodes(monkeypatch, tmp_path):
    for index in range(4):
        (tmp_path / f"video{index}").touch()
    monkeypatch.setattr(preview, "Path", lambda path: tmp_path)
    infos = [
        {"capture": True, "driver": "bcm2835 mmal"},
        {"capture": True, "driver": "uvcvideo"},
        {"capture": False, "driver": "uvcvideo"},
        {"capture": True, "driver": "bcm2835-isp"},
    ]
    monkeypatch.setattr(
        preview, "device_info", lambda path: infos[int(path.name[5:])]
    )
    assert preview.discover_cameras() == infos[:2]


def test_each_camera_has_its_own_stream_and_escaped_information():
    cameras = []
    for index in range(3):
        buffer = preview.LatestFrameBuffer()
        buffer.publish(f"frame-{index}".encode())
        cameras.append({
            "buffer": buffer,
            "info": {
                "path": f"/dev/video{index}", "name": "<webcam>",
                "driver": "uvcvideo", "bus": "usb", "serial": str(index),
                "resolution": "640 x 480", "fps": "30", "format": "MJPG",
            },
        })
    server = ThreadingHTTPServer(("127.0.0.1", 0), preview.make_handler(cameras))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        connection = HTTPConnection("127.0.0.1", server.server_port, timeout=2)
        connection.request("GET", "/")
        response = connection.getresponse()
        page = response.read().decode()
        assert response.status == 200
        assert page.count("<img ") == 3
        assert "&lt;webcam&gt;" in page
        connection.close()

        for index in range(3):
            connection = HTTPConnection("127.0.0.1", server.server_port, timeout=2)
            connection.request("GET", f"/camera/{index + 1}.mjpg")
            response = connection.getresponse()
            assert response.status == 200
            assert response.readline() == b"--frame\r\n"
            while response.readline() != b"\r\n":
                pass
            assert response.read(len(f"frame-{index}")) == f"frame-{index}".encode()
            connection.close()
    finally:
        for camera in cameras:
            camera["buffer"].close()
        server.shutdown()
        server.server_close()
        thread.join()
