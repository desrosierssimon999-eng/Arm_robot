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
- `POST /api/v1/motors/saved-position` saves the current M1–M6 positions;
  `POST /api/v1/motors/saved-position/set` restores them after explicit
  operator confirmation. `GET /api/v1/motors/saved-position` reports whether a
  saved position is available.
- `POST /api/v1/safety/stop` and `POST /api/v1/safety/reset` control the
  latched software stop.

