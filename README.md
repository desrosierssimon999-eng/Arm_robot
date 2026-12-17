# Arm robot controller

The controller is split into hardware-independent kinematics, hardware adapters,
services, and a Flask web layer. The Craig modified-DH implementation remains
unchanged; `arm_kinematics.py` is a compatibility re-export.

## Project layout

- `robot_arm/config.py` validates DH-adjacent mechanical settings and deployment
  configuration.
- `robot_arm/kinematics/` contains the Craig modified-DH model and pure joint /
  differential-wrist encoder conversions.
- `robot_arm/hardware/` provides driver protocols, a simulation backend, the
  MKS SocketCAN adapter, and the PCA9685 gripper adapter.
- `robot_arm/services/` serializes motion, handles calibration persistence,
  coordinates the asyncio loop, and latches software stops.
- `robot_arm/web/` contains the Flask app factory, POST-based API, Jinja
  templates, CSS, and JavaScript.
- `run.py` is the production entry point. `remote_control_cell.py` is a
  simulation-only compatibility entry point.

## Run and test

Install the web dependencies and start safely in simulation mode:

```sh
python -m pip install -r requirements.txt
python run.py
```

Simulation is the default. Install development dependencies and run the test
suite with:

```sh
python -m pip install -r requirements-dev.txt
pytest -q
```

Tests live in `tests/`; `pytest.ini` limits discovery to that folder while
keeping the repository root importable.

## Three-camera preview

On the Raspberry Pi, install OpenCV and `v4l2-ctl` (Raspberry Pi OS packages
`python3-opencv` and `v4l-utils`), then run:

```sh
python3 explo/three_camera_preview.py
```

Open `http://127.0.0.1:8081/` to see up to three live V4L2 cameras and their
reported device, name, driver, bus, serial number, negotiated resolution,
nominal FPS, and pixel format. Metadata-only video nodes are excluded.
If fewer than three cameras are detected, the available ones are shown with a
warning. To select three specific devices, use for example
`--devices /dev/video0 /dev/video1 /dev/video3`. Device numbers can change
after reconnecting; `/dev/v4l/by-id/` paths can also be used. `--width`,
`--height`, and `--port` are optional; the default preview size is 640x480.
MJPEG is requested to reduce USB bandwidth, but the negotiated mode is shown.
The FPS is the device-reported nominal rate, not a measured live rate.

The viewer uses V4L2, including the legacy Raspberry Pi camera driver; it does
not discover libcamera/Picamera2-only CSI cameras. Make sure no other process
is using the cameras. When connected over SSH, forward the loopback-only server
with `ssh -L 8081:127.0.0.1:8081 user@robot-host` and open the URL locally.
Press Ctrl+C to stop.

## Bottle camera alignment

Run `python bottle_follower.py` on the computer connected to the camera. It
detects COCO bottles, pans toward the detected bottle's image center, and
serves the annotated video at `http://127.0.0.1:8080/`. When running over SSH,
start it headlessly on the robot:

```sh
python bottle_follower.py --headless
```

Then, from your local computer, open an SSH tunnel:

```sh
ssh -L 8080:127.0.0.1:8080 user@robot-host
```

Open `http://127.0.0.1:8080/` in your local browser. The stream server binds
only to the robot's loopback interface; do not expose it directly to the
network. The local OpenCV window is also available when not using `--headless`;
press `q` to stop there, or use Ctrl+C in headless mode. The camera servo uses
PCA9685 channel 0 by default (override with `CAMERA_SERVO_CHANNEL`). Its angle
starts at 120° and is limited to 30°–150°. If increasing the angle points the
camera left instead of right, run with `CAMERA_SERVO_DIRECTION=-1` (default
`1`). Test in a clear area before use.

The script uses `yolo26n_ncnn_model/` if that pre-exported NCNN model directory
is present; otherwise it runs `yolo26n.pt` with PyTorch and does not export on
the Raspberry Pi. To create the NCNN directory, export once on a compatible
computer with `python -c "from ultralytics import YOLO; YOLO('yolo26n.pt').export(format='ncnn')"`
and copy the resulting directory to the Pi.
The camera loop processes at most one frame every 0.5 seconds (about 2 FPS) to
reduce processing load; if inference itself takes longer, the actual rate will
be lower. The console prints inference duration for each frame and logs each
servo angle change.

## Integrated bottle cameras

In hardware mode, the main app starts independent previews and YOLO detectors
for two cameras. Each camera has its own start/stop following button; stopping
one does not stop the other. The camera 1 panel displays the calibrated camera
angle, pan-servo angle, fixed Y position, and Random Forest predicted X. The
saved model predicts `manual_x`; the environment-based default supplies
`manual_y=-15` as a feature.
Use the panel button to start or stop servo following. The preview remains
available while following is stopped. When a bottle is detected, a line joins
the frame center and the midpoint of the top edge of its bounding box. Pan and
tilt track that point. The line is green when both offsets are within the
tracking deadband (currently ±2 pixels), and red otherwise. Both signed offsets
are displayed; no line is shown without a bottle.

Camera 1 uses `/dev/video3` by default (`CAMERA_DEVICE`); camera 2 uses
`/dev/video1` (`CAMERA2_DEVICE`). These must be different devices. Use stable
`/dev/v4l/by-id/` paths if available: `/dev/video` numbers can change after
reconnecting cameras or rebooting.

Camera 1 pan defaults to PCA9685 channel 14, tilt to channel 15, camera 2 pan
to channel 12, camera 2 tilt to channel 13, and the gripper to channel 0; all
must use separate channels. Override with `CAMERA_SERVO_CHANNEL`,
`CAMERA_TILT_SERVO_CHANNEL`, `CAMERA2_SERVO_CHANNEL`,
`CAMERA2_TILT_SERVO_CHANNEL`, and `SERVO_CHANNEL` if the wiring differs.
`CAMERA2_TILT_SERVO_DIRECTION` (default `-1`) flips camera 2's tilt direction. The camera
servos move to their starting angles on startup (camera 1: 76° pan and 90°
tilt; camera 2: 90° pan and 90° tilt), even before following is enabled. Configure
`CAMERA_SERVO_DIRECTION` and `CAMERA_SERVO_CLOCKWISE_ANGLE_SIGN` to match the
camera mechanism, `CAMERA_FIXED_Y` to change the known Y coordinate, and
`CAMERA_ARM_TARGET_Z` to change the absolute arm target height (240 mm by
default). Camera model X and Y coordinates are trained in centimeters and are
converted to millimeters for the dashboard and arm target. The displayed ΔZ is
calculated from the live DH-calibrated tool Z.
Set `camera_servo_direction` in `robot_arm/config.py` to `1` or `-1` to choose
the default tracking direction; `CAMERA_SERVO_DIRECTION` overrides it. Restart
the app after changing either setting.
Camera 1 tilt direction defaults to `-1`; override with
`CAMERA_TILT_SERVO_DIRECTION` if needed. If the tilt servo runs to its 5° or
175° limit with the bottle top far from the frame center, its direction is
inverted. Camera 2 pans on the bottle bounding-box center and tilts on its top
edge, with no position prediction. Its pan direction defaults to `1`
(`CAMERA2_SERVO_DIRECTION`) and its tilt direction to `-1`
(`CAMERA2_TILT_SERVO_DIRECTION`); flip either if the camera moves away from the
bottle.
Test in a clear area, with the
mechanism free to move, and stop following immediately if the camera moves
away from the target. Servo travel is limited to 5°–175° and each tracking step
can be up to 50°.

The X-position model was trained using the bottle bounding-box center and a
fixed camera setup, not variable tilt. The app still supplies the box center
to that model, but its predictions may be inaccurate as tilt changes. Do not
rely on the predicted X for arm motion until it has been recalibrated or
validated for the new setup.
The app uses `camera/model/random_forest.joblib` and the root
`yolo26n_ncnn_model/` detector when present. Ensure the app's Python environment
has the model's compatible NumPy/scikit-learn versions plus pandas and the
existing YOLO/OpenCV/ServoKit hardware dependencies. Camera control is only
available in hardware mode and remains subject to hardware-mode authentication
and loopback binding requirements.

## M1 KY-003 homing scan

`explo/ky003_home.py` scans MKS motor 1 using the active-low KY-003 sensor on
BCM GPIO 17. It seeks in 10° chunks while polling the sensor, backs off 2°,
re-approaches in 0.5° steps, records both sensor edges, and moves M1 to the
window midpoint. It prints edge, midpoint, joint-angle, and raw motor positions.

The scan requires explicit hardware mode and a deliberate confirmation:

```sh
export ROBOT_MODE=hardware
export HOME_SCAN_DIRECTION=1
python explo/ky003_home.py --confirm
```

`HOME_SCAN_DIRECTION` accepts `1` or `-1`. Tune `HOME_SCAN_SPEED_DEG_PER_SEC`,
`HOME_COARSE_STEP_DEGREES`, `HOME_BACKOFF_DEGREES`, and
`HOME_FINE_STEP_DEGREES` to the installation. Travel limits default to 180° for
the initial seek and 45° for edge searches; both are configurable. Verify the
scan direction and clear the arm path before enabling the hardware.

### Homing button (all joints)

The web app has a **Home joints (KY-003)** button next to **Capture DH zero**.
It runs the same scan as the script, but per *joint*: each KY-003 is mounted on
a joint, not a motor. J1–J4 move their own motor; J5 and J6 use the
differential wrist mapping (both M5 and M6 move, and the other wrist joint is
held still). Joints are homed in order J1→J6, each ending centered on its
sensor. The routine does not change the DH-zero calibration; capture DH zero
afterwards if you want to use the sensor position as the reference. The button
asks for confirmation, honors the software stop, and stops the motors if a
sensor is not found (the error names the joint). It also works in simulation.

Only joints with a configured sensor are homed. The default is J1 on BCM
GPIO 17. When you wire more joints, give each its own pin (a pin cannot be
shared) with comma-separated values in joint order; empty or `none` means no
sensor:

```sh
export HOME_SENSOR_GPIO_PINS=17,27,22,23,24,25   # J1..J6
export HOME_SCAN_DIRECTIONS=1,1,1,1,1,1          # scan direction per joint (1 or -1)
```

`HOME_SCAN_SPEED_DEG_PER_SEC`, `HOME_COARSE_STEP_DEGREES`,
`HOME_BACKOFF_DEGREES`, `HOME_FINE_STEP_DEGREES`, `HOME_MAX_SEEK_DEGREES`,
`HOME_MAX_EDGE_SEARCH_DEGREES`, `HOME_SENSOR_POLL_SECONDS`, and
`HOME_SENSOR_DEBOUNCE_SAMPLES` apply to every joint. Scan directions are in
joint-angle space. Verify them, and clear the arm path, before homing.

Hardware mode must be selected explicitly and requires the existing
`mks_servo_can` and Adafruit ServoKit hardware dependencies in the selected
Python environment:

```sh
export ROBOT_MODE=hardware
export ROBOT_AUTH_USER='operator'
export ROBOT_AUTH_PASSWORD='use-a-unique-secret'
export ROBOT_SECRET_KEY='use-a-separate-random-secret'
python run.py
```

Waitress serves the app as a single process with multiple request threads; the
service-level lock serializes robot motion. The server binds to `127.0.0.1` by
default, and hardware mode refuses non-loopback binds. Use a local
TLS-terminating reverse proxy for remote access; hardware mode uses secure
session cookies and requires HTTP Basic authentication. Do not run multiple
application processes against the same physical arm.

## Calibration and safety

DH-zero capture only reads encoder positions; it does not move the arm. The
versioned JSON calibration is written atomically. After a restart, a saved
calibration remains inactive until an operator verifies the arm's physical
pose and explicitly confirms it in the UI.

The UI can separately save the measured absolute positions of M1–M6 to
`data/saved_motor_positions.json` and restore them later in the same or a later
run. This file is separate from DH calibration; the claw is not included.
Restoring requires explicit operator confirmation and is rejected if the saved
motor direction signs or gear ratios no longer match the configuration. Set
`ROBOT_SAVED_MOTOR_POSITIONS_PATH` to change the saved-position file path.

All movement endpoints use `POST`; legacy command URLs remain aliases but reject
`GET`. Browser commands require the session CSRF token. Manual, Cartesian,
gripper, calibration, and diagnostic movement operations share a global
asyncio motion lock. The `/stop` endpoint calls the CAN driver's software
emergency-stop operation and stops further commands until an operator confirms
a reset. The CAN call cancels motion but does not isolate motor power; the
gripper stop is software-cooperative.

**No hardwired or safety-rated emergency-stop hardware is installed or
implemented by this software.** The CAN stop is not a substitute for a physical
emergency-stop circuit, safety relay, guarded workspace, or risk assessment.
Do not use the prototype for unattended or safety-critical motion.

The separate joint-direction diagnostic is available at
`/joint-direction-check` when running `check_motor_directions.py`. Each
successful request commands a single +1° DH joint step; test only in a clear
area and be prepared to remove motor power.

## API outline

- `GET /api/v1/status` and `GET /api/v1/robot-state` are read-only.
- `POST /api/v1/manual/<command>`, `POST /api/v1/cartesian/jog`,
  `POST /api/v1/cartesian/preview`, and `POST /api/v1/gripper/<action>` handle
  movement and preview.
- Cartesian XYZ preview and jog remain position-only. The separate gripper
  approach tool previews with `POST /api/v1/cartesian/approach/preview` and
  applies with `POST /api/v1/cartesian/approach`, accepting an `orientation`
  value of `left`, `right`, `front`, `back`, `top`, or `bottom` (default `top`).
  The tool's +Z axis points along base −X, +X, +Y, −Y, −Z, or +Z respectively.
- `POST /api/v1/calibration/zero` captures encoder offsets;
  `POST /api/v1/calibration/confirm` activates a saved calibration for the
  current run.
- `POST /api/v1/homing` homes the joints that have a home sensor (or the
  `joints` list in the JSON body); it requires `operator_confirmed: true` and
  returns each joint's sensor edges and centered angle.
- `POST /api/v1/motors/saved-position` saves the current M1–M6 positions;
  `POST /api/v1/motors/saved-position/set` restores them after explicit
  operator confirmation. `GET /api/v1/motors/saved-position` reports whether a
  saved position is available.
- `POST /api/v1/safety/stop` and `POST /api/v1/safety/reset` control the
  latched software stop.

