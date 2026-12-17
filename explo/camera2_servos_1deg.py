"""Minimal web app to test two PCA9685 servos (camera 2) with a live camera view.

Run on the Raspberry Pi, then open http://<pi-ip>:5000/ from another computer.
Keys (no Enter needed, hold to repeat):
  a / d : servo A  -1 / +1 deg
  w / s : servo B  +1 / -1 deg
  c     : center both servos
"""

import argparse
import threading
import time

import cv2
from adafruit_servokit import ServoKit
from flask import Flask, Response, jsonify
from waitress import serve

parser = argparse.ArgumentParser()
parser.add_argument("--ch-a", type=int, default=15, help="PCA9685 channel of servo A")
parser.add_argument("--ch-b", type=int, default=14, help="PCA9685 channel of servo B")
parser.add_argument("--start", type=float, default=90.0, help="start angle")
parser.add_argument("--min-us", type=int, default=1000)
parser.add_argument("--max-us", type=int, default=2000)
parser.add_argument("--video-device", default="/dev/video3")
parser.add_argument("--host", default="0.0.0.0")
parser.add_argument("--port", type=int, default=5000)
args = parser.parse_args()

kit = ServoKit(channels=16, address=0x40)
channels = {"a": args.ch_a, "b": args.ch_b}
angles = {"a": args.start, "b": args.start}
moves = {"a": ("a", -1), "d": ("a", 1), "w": ("b", 1), "s": ("b", -1)}
servo_lock = threading.Lock()

for key, ch in channels.items():
    servo = kit.servo[ch]
    servo.set_pulse_width_range(args.min_us, args.max_us)
    servo.actuation_range = 180
    servo.angle = angles[key]

capture = cv2.VideoCapture(args.video_device, cv2.CAP_V4L2)
if not capture.isOpened():
    raise SystemExit(f"Could not open {args.video_device}")
latest_jpeg = None


def capture_loop():
    global latest_jpeg
    while True:
        ok, frame = capture.read()
        if not ok:
            time.sleep(0.1)
            continue
        ok, jpeg = cv2.imencode(".jpg", frame)
        if ok:
            latest_jpeg = jpeg.tobytes()


def set_angle(key, target):
    angles[key] = max(0.0, min(180.0, target))
    kit.servo[channels[key]].angle = angles[key]


PAGE = """<!doctype html>
<title>Camera 2 servos</title>
<body style="background:#111;color:#eee;font-family:sans-serif;text-align:center">
<img src="/stream" style="max-width:100%">
<p id="angles"></p>
<p>a/d: servo A &nbsp; w/s: servo B &nbsp; c: center</p>
<script>
async function send(key) {
  const r = await fetch("/move/" + key, {method: "POST"});
  const a = await r.json();
  document.getElementById("angles").textContent = "A=" + a.a + "  B=" + a.b;
}
addEventListener("keydown", e => {
  if ("adwsc".includes(e.key) && e.key.length === 1) send(e.key);
});
send("none");
</script>
"""

app = Flask(__name__)


@app.get("/")
def index():
    return PAGE


@app.get("/stream")
def stream():
    def frames():
        last = None
        while True:
            if latest_jpeg is None or latest_jpeg is last:
                time.sleep(0.01)
                continue
            last = latest_jpeg
            yield (b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + last + b"\r\n")

    return Response(frames(), mimetype="multipart/x-mixed-replace; boundary=frame")


@app.post("/move/<key>")
def move(key):
    with servo_lock:
        if key in moves:
            name, delta = moves[key]
            set_angle(name, angles[name] + delta)
        elif key == "c":
            for name in angles:
                set_angle(name, 90.0)
        return jsonify(a=round(angles["a"]), b=round(angles["b"]))


if __name__ == "__main__":
    threading.Thread(target=capture_loop, daemon=True).start()
    print(f"Open http://<raspberry-pi-ip>:{args.port}/")
    try:
        serve(app, host=args.host, port=args.port, threads=8)
    finally:
        for ch in channels.values():
            kit.servo[ch].angle = None
        kit._pca.deinit()
        capture.release()
