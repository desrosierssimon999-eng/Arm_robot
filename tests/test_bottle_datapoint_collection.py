import csv
import json
from http.client import HTTPConnection
from http.server import ThreadingHTTPServer
from pathlib import Path
from runpy import run_path
import threading

import pytest


_script = run_path(
    str(Path(__file__).resolve().parents[1] / "camera" / "bottle_datapoint_collection.py")
)
DataPointLogger = _script["DataPointLogger"]
LatestFrameBuffer = _script["LatestFrameBuffer"]
NoStableDetectionError = _script["NoStableDetectionError"]
make_stream_handler = _script["make_stream_handler"]


def test_datapoint_csv_saves_box_metrics_direction_and_manual_coordinates(tmp_path):
    csv_path = tmp_path / "points.csv"
    logger = DataPointLogger(csv_path, start_angle=30)
    logger.set_detection((10, 20, 50, 80), servo_angle=45)

    row = logger.save("120.5", "240")

    assert row["id"] == 1
    assert row["approach_direction"] == 1
    assert row["previous_servo_angle"] == 30
    assert row["servo_angle"] == 45
    assert row["bbox_x_center"] == 30
    assert row["bbox_y_center"] == 50
    assert row["bbox_width"] == 40
    assert row["bbox_height"] == 60
    assert row["bbox_area"] == 2400
    assert row["manual_x"] == 120.5
    assert row["manual_y"] == 240

    with csv_path.open(newline="", encoding="utf-8") as csv_file:
        saved_rows = list(csv.DictReader(csv_file))

    assert len(saved_rows) == 1
    assert saved_rows[0]["id"] == "1"
    assert tuple(saved_rows[0]) == DataPointLogger.fieldnames


def test_datapoint_direction_and_ids_continue_from_existing_csv(tmp_path):
    csv_path = tmp_path / "points.csv"
    first_logger = DataPointLogger(csv_path, start_angle=30)
    first_logger.set_detection((0, 0, 20, 40), servo_angle=45)
    first_logger.save(1, 2)

    second_logger = DataPointLogger(csv_path, start_angle=30)
    second_logger.set_detection((5, 5, 25, 45), servo_angle=42)
    second_row = second_logger.save(3, 4)

    assert second_row["id"] == 2
    assert second_row["approach_direction"] == -1
    assert second_row["previous_servo_angle"] == 45


def test_datapoint_requires_stable_detection_and_finite_manual_coordinates(tmp_path):
    logger = DataPointLogger(tmp_path / "points.csv", start_angle=30)

    with pytest.raises(NoStableDetectionError):
        logger.save(1, 2)

    logger.set_detection((0, 0, 10, 10), servo_angle=30)
    with pytest.raises(ValueError, match="finite"):
        logger.save(float("nan"), 2)


def test_go_and_save_http_actions(tmp_path):
    tracking_event = threading.Event()
    logger = DataPointLogger(tmp_path / "points.csv", start_angle=30)
    frame_buffer = LatestFrameBuffer()
    server = ThreadingHTTPServer(
        ("127.0.0.1", 0),
        make_stream_handler(frame_buffer, tracking_event, logger),
    )
    server_thread = threading.Thread(target=server.serve_forever, daemon=True)
    server_thread.start()
    connection = HTTPConnection("127.0.0.1", server.server_port, timeout=2)
    try:
        connection.request("POST", "/go")
        response = connection.getresponse()
        assert response.status == 200
        assert json.loads(response.read())["message"] == "Bottle tracking started"
        assert tracking_event.is_set()

        logger.set_detection((10, 20, 50, 80), servo_angle=45)
        connection.request(
            "POST",
            "/save",
            body="manual_x=12.5&manual_y=24",
            headers={"Content-Type": "application/x-www-form-urlencoded"},
        )
        response = connection.getresponse()
        assert response.status == 200
        assert json.loads(response.read())["id"] == 1
    finally:
        connection.close()
        frame_buffer.close()
        server.shutdown()
        server.server_close()
        server_thread.join()
