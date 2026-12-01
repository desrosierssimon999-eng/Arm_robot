from flask import Flask, jsonify, render_template_string, request
import asyncio
import logging
import math
import threading
import time
from adafruit_servokit import ServoKit
from mks_servo_can import CANInterface, Axis, RotaryKinematics, const
from arm_kinematics import (
    DH_PARAMETERS,
    forward_kinematics,
    forward_kinematics_points,
    inverse_kinematics_xyz,
)

app = Flask(__name__)

# LOW shows key events, MEDIUM adds actions, and HIGH adds diagnostic values.
# Sections cover Flask/server, DH/IK calculations, and motors/CAN/gripper.
# Set any LOG_SECTIONS entry to False to silence that part of the application.
LOG_DETAIL_LEVEL = "LOW"
LOG_SECTIONS = {
    "server": True,
    "calculations": True,
    "motor": True,
}
_LOG_DETAIL_RANK = {"LOW": 1, "MEDIUM": 2, "HIGH": 3}

if LOG_DETAIL_LEVEL not in _LOG_DETAIL_RANK:
    raise ValueError("LOG_DETAIL_LEVEL must be LOW, MEDIUM, or HIGH")

_LOGGER = logging.getLogger("arm_robot")
_LOGGER.setLevel(logging.DEBUG)
_LOGGER.propagate = False
if not _LOGGER.handlers:
    _handler = logging.StreamHandler()
    _handler.setFormatter(
        logging.Formatter("%(asctime)s %(levelname)s %(name)s %(message)s")
    )
    _LOGGER.addHandler(_handler)

_werkzeug_logger = logging.getLogger("werkzeug")
_werkzeug_logger.disabled = not LOG_SECTIONS["server"]
_werkzeug_logger.setLevel(
    logging.INFO if LOG_DETAIL_LEVEL in ("MEDIUM", "HIGH") else logging.WARNING
)


class _ComponentLogFilter(logging.Filter):
    """Apply the app's section and detail settings to CAN-library log records."""

    def filter(self, record):
        is_calculation = (
            record.name.startswith("mks_servo_can.kinematics")
            or record.name.startswith("mks_servo_can.robot_kinematics")
        )
        section = "calculations" if is_calculation else "motor"
        detail = (
            "HIGH"
            if record.levelno <= logging.DEBUG
            else "MEDIUM"
            if record.levelno <= logging.INFO
            else "LOW"
        )
        return (
            LOG_SECTIONS[section]
            and _LOG_DETAIL_RANK[detail] <= _LOG_DETAIL_RANK[LOG_DETAIL_LEVEL]
        )


_CAN_LOGGER = logging.getLogger("mks_servo_can")
_CAN_LOGGER.setLevel(logging.DEBUG)
_CAN_LOGGER.propagate = False
_CAN_LOGGER.disabled = False
if not _CAN_LOGGER.handlers:
    _can_handler = logging.StreamHandler()
    _can_handler.setFormatter(
        logging.Formatter("%(asctime)s %(levelname)s %(name)s %(message)s")
    )
    _can_handler.addFilter(_ComponentLogFilter())
    _CAN_LOGGER.addHandler(_can_handler)


def log_event(section, detail, message, *, severity=logging.INFO):
    """Write an application log when its section and detail are enabled."""
    if section not in LOG_SECTIONS:
        raise ValueError(f"Unknown log section: {section}")
    if detail not in _LOG_DETAIL_RANK:
        raise ValueError(f"Unknown log detail level: {detail}")
    if not LOG_SECTIONS[section]:
        return
    if _LOG_DETAIL_RANK[detail] <= _LOG_DETAIL_RANK[LOG_DETAIL_LEVEL]:
        _LOGGER.log(severity, "[%s] %s", section.upper(), message)


# Variables globales
can_if = None
motor1 = None
motor2 = None
motor3 = None
motor4 = None # Added motor4
motor5 = None # Added motor5
motor6 = None # Added motor6
motor_loop = None
speed_percent = {f"motor{i}": 100 for i in range(1, 8)}
INCREMENT_DEFAULTS = {
    "motor1": 200,
    "motor2": 500,
    "motor3": 400,
    "motor4": 200,
    "motor5": 250,
    "motor6": 250,
    "motor7": 50,
}
increments = INCREMENT_DEFAULTS.copy()
JOINT_GEAR_RATIOS = (13.5, 150.0, 150.0, 48.0, 67.82, 67.82)
# Set each sign to 1 or -1 after verifying motor rotation against DH +.
MOTOR_DIRECTION_SIGNS = (1, 1, 1, 1, 1, 1)
# Captured from the encoders when the arm is manually aligned to DH zero.
# None keeps live-pose and Cartesian controls unavailable until calibration.
JOINT_ZERO_OFFSETS_DEGREES = None
CARTESIAN_STEP_DEFAULT_MM = 10
CARTESIAN_STEP_MIN_MM = 1
CARTESIAN_STEP_MAX_MM = 200
cartesian_increments_mm = {
    axis: CARTESIAN_STEP_DEFAULT_MM for axis in ("x", "y", "z")
}
CARTESIAN_JOINT_SPEED_DEG_PER_SEC = 2.0
MAX_CARTESIAN_JOINT_CHANGE_DEGREES = 60
cartesian_lock = threading.Lock()

#sudo ip link set can0 down
#sudo ip link set can0 type can bitrate 500000 restart-ms 100
#sudo ip link set can0 up
#/home/jesus/.pyenv/versions/3.12.2/bin/python /home/jesus/Documents/project_arm/remote_control_cell.py

# PCA9685 servo configuration
SERVO_CHANNEL = 15
servo_kit = None
current_servo_angle = 90  # Initial gripper position
servo_lock = threading.Lock()

HTML_TEMPLATE = """
<!DOCTYPE html>
<html>
<head>
    <meta name="viewport" content="width=device-width, initial-scale=1.0, maximum-scale=1.0, user-scalable=no">
    <title>Pi Motor Control</title>
    <style>
        * { box-sizing: border-box; margin: 0; padding: 0; }
        body { 
            font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, Helvetica, Arial, sans-serif; 
            background: #f2f2f7; 
            color: #1c1c1e;
            padding: 20px 10px;
            display: flex;
            flex-direction: column;
            align-items: center;
        }
        h1 { font-size: 26px; font-weight: 700; margin-bottom: 20px; text-align: center; }
        
        /* Main Container for Mobile Constraints */
        .container {
            width: 100%;
            max-width: 1000px;
            display: flex;
            flex-direction: column;
            gap: 16px;
        }
        .tool-and-calibration-controls {
            display: grid;
            grid-template-columns: minmax(220px, 0.8fr) minmax(0, 2.2fr);
            align-items: start;
            gap: 12px;
        }
        .calibration-card {
            display: flex;
            flex-direction: column;
            gap: 10px;
        }
        .calibration-card h2,
        .cartesian-panel h2,
        .manual-controls h2 {
            font-size: 17px;
        }
        .calibration-card .visual-button { width: 100%; }
        .cartesian-panel { min-width: 0; }
        .tool-jog-grid {
            display: grid;
            grid-template-columns: repeat(3, minmax(0, 1fr));
            gap: 10px;
            margin-top: 12px;
        }
        .manual-controls { min-width: 0; }
        .manual-controls > h2 { margin-bottom: 10px; }
        .manual-control-layout {
            display: grid;
            grid-template-columns: minmax(0, 3fr) minmax(200px, 1fr);
            align-items: start;
            gap: 12px;
        }
        .joint-controls-grid {
            display: grid;
            grid-template-columns: repeat(3, minmax(0, 1fr));
            gap: 10px;
            min-width: 0;
        }
        .compact-control-card { padding: 10px; }
        .compact-control-card .motor-title {
            font-size: 12px;
            line-height: 1.3;
            margin-bottom: 8px;
        }
        .compact-control-card .btn-group { gap: 6px; }
        .compact-control-card .btn {
            border-radius: 8px;
            font-size: 12px;
            line-height: 1.2;
            padding: 9px 5px;
        }
        .compact-control-card .speed-control,
        .compact-control-card .increment-control {
            font-size: 12px;
            margin-top: 8px;
        }
        .compact-control-card .speed-slider,
        .compact-control-card .increment-slider {
            margin-top: 4px;
        }
        .control-hint {
            margin-top: 10px;
            color: #636366;
            font-size: 13px;
            line-height: 1.4;
        }
        .visual-card {
            background: #ffffff;
            border-radius: 14px;
            padding: 14px;
            box-shadow: 0 2px 8px rgba(0,0,0,0.05);
        }
        .visual-heading, .visual-actions {
            display: flex;
            justify-content: space-between;
            align-items: center;
            gap: 12px;
        }
        .visual-heading { margin-bottom: 10px; }
        .visual-heading-actions { display: flex; flex-wrap: wrap; gap: 8px; }
        .visual-heading h2 { font-size: 18px; }
        .pose-status, .target-status {
            color: #636366;
            font-size: 13px;
            line-height: 1.4;
            margin-top: 6px;
        }
        .target-status.warning { color: #b42318; font-weight: 700; }
        .pose-status { overflow-wrap: anywhere; white-space: pre-line; }
        .visual-grid {
            display: grid;
            grid-template-columns: repeat(2, minmax(0, 1fr));
            gap: 12px;
        }
        .view-card {
            min-width: 0;
            border: 1px solid #e5e5ea;
            border-radius: 10px;
            padding: 8px;
        }
        .view-card-heading {
            display: flex;
            align-items: center;
            justify-content: space-between;
            gap: 8px;
        }
        .view-card h3 {
            color: #636366;
            font-size: 13px;
            font-weight: 600;
            margin: 2px 4px 6px;
        }
        .robot-view { display: block; width: 100%; height: auto; }
        .rotatable-view { cursor: grab; touch-action: none; }
        .rotatable-view.is-dragging { cursor: grabbing; }
        .rotatable-view:focus-visible { outline: 2px solid #007aff; outline-offset: 2px; }
        .view-reset { flex: none; font-size: 12px; padding: 6px 8px; }
        .view-hint {
            color: #636366;
            font-size: 12px;
            line-height: 1.4;
            margin-top: 8px;
        }
        .visual-legend {
            display: flex;
            flex-wrap: wrap;
            gap: 12px;
            margin-top: 10px;
            color: #636366;
            font-size: 12px;
        }
        .legend-item { display: inline-flex; align-items: center; gap: 5px; }
        .legend-swatch { width: 10px; height: 10px; border-radius: 50%; }
        .legend-current { background: #007aff; }
        .legend-predicted { background: #34c759; }
        .legend-target { background: #ff3b30; }
        .segment-details { margin-top: 14px; }
        .segment-details h3 {
            color: #1c1c1e;
            font-size: 14px;
            margin-bottom: 6px;
        }
        .segment-table-scroll { overflow-x: auto; }
        .segment-table {
            border-collapse: collapse;
            font-size: 12px;
            min-width: 700px;
            width: 100%;
        }
        .segment-table th, .segment-table td {
            border-bottom: 1px solid #e5e5ea;
            padding: 7px 9px;
            text-align: right;
            white-space: nowrap;
        }
        .segment-table th:first-child, .segment-table td:first-child {
            text-align: left;
        }
        .segment-table thead { color: #636366; }
        .calculation-details {
            border: 1px solid #e5e5ea;
            border-radius: 10px;
            margin-top: 12px;
        }
        .calculation-details summary {
            cursor: pointer;
            font-size: 14px;
            font-weight: 600;
            padding: 10px 12px;
        }
        .calculation-details-content {
            padding: 0 12px 12px;
        }
        .calculation-details-content section { margin-top: 12px; }
        .calculation-details-content h4 {
            font-size: 13px;
            margin-bottom: 5px;
        }
        .calculation-details-content p {
            color: #636366;
            font-size: 12px;
            line-height: 1.5;
            margin: 4px 0;
        }
        .calculation-details-content pre {
            background: #f7f7fa;
            border-radius: 6px;
            font: 12px/1.5 ui-monospace, SFMono-Regular, Menlo, monospace;
            margin: 5px 0;
            overflow-x: auto;
            padding: 8px;
            white-space: pre;
        }
        .target-form {
            display: grid;
            grid-template-columns: repeat(3, minmax(75px, 1fr)) auto;
            gap: 8px;
            align-items: end;
            margin-top: 12px;
        }
        .target-form label {
            color: #636366;
            display: flex;
            flex-direction: column;
            font-size: 12px;
            gap: 4px;
        }
        .target-form input {
            border: 1px solid #c7c7cc;
            border-radius: 8px;
            font: inherit;
            min-width: 0;
            padding: 9px;
        }
        .visual-button {
            background: #007aff;
            border: 0;
            border-radius: 8px;
            color: #fff;
            cursor: pointer;
            font: inherit;
            font-weight: 600;
            padding: 10px 12px;
        }
        .visual-button.secondary {
            background: #e5e5ea;
            color: #1c1c1e;
        }
        @media (max-width: 700px) {
            .tool-and-calibration-controls,
            .manual-control-layout { grid-template-columns: 1fr; }
            .joint-controls-grid { grid-template-columns: repeat(2, minmax(0, 1fr)); }
            .tool-jog-grid { grid-template-columns: 1fr; }
            .visual-grid { grid-template-columns: 1fr; }
            .visual-heading, .visual-actions { align-items: flex-start; flex-direction: column; }
            .target-form { grid-template-columns: repeat(3, minmax(0, 1fr)); }
            .target-form button { grid-column: span 3; }
        }
        @media (max-width: 420px) {
            .joint-controls-grid { grid-template-columns: 1fr; }
        }

        /* Motor Control Card Layout */
        .motor-card {
            background: #ffffff;
            border-radius: 14px;
            padding: 14px;
            box-shadow: 0 2px 8px rgba(0,0,0,0.05);
        }
        .motor-title {
            font-size: 15px;
            font-weight: 600;
            color: #8e8e93;
            margin-bottom: 10px;
            text-transform: uppercase;
            letter-spacing: 0.5px;
        }

        /* Button Grid Layout (2 actions per row side-by-side) */
        .btn-group {
            display: flex;
            gap: 10px;
        }
        .speed-control, .increment-control {
            display: flex;
            justify-content: space-between;
            margin-top: 12px;
            font-size: 14px;
            font-weight: 600;
        }
        .speed-slider, .increment-slider {
            width: 100%;
            margin-top: 8px;
            accent-color: #007aff;
        }
        .btn {
            flex: 1;
            padding: 16px 8px;
            font-size: 16px;
            font-weight: 600;
            color: #ffffff;
            background: #007aff; /* Apple Blue */
            border: none;
            border-radius: 10px;
            cursor: pointer;
            box-shadow: 0 2px 4px rgba(0,122,255,0.15);
            transition: opacity 0.1s ease;
        }
        .btn:active { opacity: 0.7; }
        
        /* Master Stop Button Configuration */
        .btn-stop {
            background: #ff3b30; /* Apple Red */
            padding: 20px;
            font-size: 20px;
            margin-top: 10px;
            box-shadow: 0 4px 10px rgba(255,59,48,0.25);
        }
    </style>
</head>
<body>
    <div class="container">
        <h1>Remote Control</h1>
        <div class="tool-and-calibration-controls">
            <section class="visual-card calibration-card" aria-label="DH zero calibration">
                <h2>DH Zero Calibration</h2>
                <button class="visual-button secondary" type="button" onclick="calibrateZeroPose()">Capture DH zero</button>
                <p class="pose-status" id="pose-status" role="status">Reference model, not measured: all six joint angles are 0°. Align the arm to DH zero, then capture encoder offsets; this does not move the motors. Capture again after each app restart.</p>
            </section>
            <section class="visual-card cartesian-panel" aria-label="Cartesian tool controls">
                <h2>Tool controls (X, Y, Z)</h2>
                <p class="control-hint">Choose an independent 1–200 mm increment for each axis. A jog can be rejected if it is unreachable or any joint would move more than 30°. Capture the DH zero before moving.</p>
                <div class="tool-jog-grid">
                    <div class="motor-card compact-control-card">
                        <div class="motor-title">Tool X</div>
                        <div class="btn-group">
                            <button class="btn" onclick="jogCartesian('x', 1)">X + (<span id="cartesian-step-plus-x">{{ cartesian_increments_mm['x'] }}</span> mm)</button>
                            <button class="btn" onclick="jogCartesian('x', -1)">X − (<span id="cartesian-step-minus-x">{{ cartesian_increments_mm['x'] }}</span> mm)</button>
                        </div>
                        <label class="increment-control" for="cartesian-step-x"><span>Increment</span><output id="cartesian-step-value-x">{{ cartesian_increments_mm['x'] }} mm</output></label>
                        <input class="increment-slider" id="cartesian-step-x" type="range" min="{{ cartesian_step_min_mm }}" max="{{ cartesian_step_max_mm }}" step="1" value="{{ cartesian_increments_mm['x'] }}" aria-label="Tool X increment per press in millimeters" oninput="updateCartesianStepLabel('x', this.value)" onchange="setCartesianIncrement('x', this.value)">
                    </div>
                    <div class="motor-card compact-control-card">
                        <div class="motor-title">Tool Y</div>
                        <div class="btn-group">
                            <button class="btn" onclick="jogCartesian('y', 1)">Y + (<span id="cartesian-step-plus-y">{{ cartesian_increments_mm['y'] }}</span> mm)</button>
                            <button class="btn" onclick="jogCartesian('y', -1)">Y − (<span id="cartesian-step-minus-y">{{ cartesian_increments_mm['y'] }}</span> mm)</button>
                        </div>
                        <label class="increment-control" for="cartesian-step-y"><span>Increment</span><output id="cartesian-step-value-y">{{ cartesian_increments_mm['y'] }} mm</output></label>
                        <input class="increment-slider" id="cartesian-step-y" type="range" min="{{ cartesian_step_min_mm }}" max="{{ cartesian_step_max_mm }}" step="1" value="{{ cartesian_increments_mm['y'] }}" aria-label="Tool Y increment per press in millimeters" oninput="updateCartesianStepLabel('y', this.value)" onchange="setCartesianIncrement('y', this.value)">
                    </div>
                    <div class="motor-card compact-control-card">
                        <div class="motor-title">Tool Z</div>
                        <div class="btn-group">
                            <button class="btn" onclick="jogCartesian('z', 1)">Z + (<span id="cartesian-step-plus-z">{{ cartesian_increments_mm['z'] }}</span> mm)</button>
                            <button class="btn" onclick="jogCartesian('z', -1)">Z − (<span id="cartesian-step-minus-z">{{ cartesian_increments_mm['z'] }}</span> mm)</button>
                        </div>
                        <label class="increment-control" for="cartesian-step-z"><span>Increment</span><output id="cartesian-step-value-z">{{ cartesian_increments_mm['z'] }} mm</output></label>
                        <input class="increment-slider" id="cartesian-step-z" type="range" min="{{ cartesian_step_min_mm }}" max="{{ cartesian_step_max_mm }}" step="1" value="{{ cartesian_increments_mm['z'] }}" aria-label="Tool Z increment per press in millimeters" oninput="updateCartesianStepLabel('z', this.value)" onchange="setCartesianIncrement('z', this.value)">
                    </div>
                </div>
            </section>
        </div>
        <section class="manual-controls" aria-label="Single motor controls">
            <h2>Single motor controls</h2>
            <div class="manual-control-layout">
                <section class="joint-controls-grid" aria-label="Joint motor controls">
        <!-- Motor 1 -->
        <div class="motor-card compact-control-card">
            <div class="motor-title">Motor 1 (Horizontal)</div>
            <div class="btn-group">
                <button class="btn" onclick="fetch('/forward')">FORWARD ⬆️</button>
                <button class="btn" onclick="fetch('/backward')">BACKWARD ⬇️</button>
            </div>
            <label class="speed-control" for="speed-1"><span>Speed</span><output id="speed-value-1">{{ speed_percent['motor1'] }}%</output></label>
            <input class="speed-slider" id="speed-1" type="range" min="10" max="100" step="1" value="{{ speed_percent['motor1'] }}" aria-label="Motor 1 speed" oninput="updateSpeedLabel(1, this.value)" onchange="setSpeed(1, this.value)">
            <label class="increment-control" for="increment-1"><span>Increment</span><output id="increment-value-1">{{ increments['motor1'] }} units</output></label>
            <input class="increment-slider" id="increment-1" type="range" min="10" max="200" step="10" value="{{ increments['motor1'] }}" aria-label="Motor 1 increment per press" oninput="updateIncrementLabel(1, this.value)" onchange="setIncrement(1, this.value)">
        </div>
        
        <!-- Motor 2 -->
        <div class="motor-card compact-control-card">
            <div class="motor-title">Motor 2 (Vertical)</div>
            <div class="btn-group">
                <button class="btn" onclick="fetch('/upward')">UPWARD ⬆️</button>
                <button class="btn" onclick="fetch('/downward')">DOWNWARD ⬇️</button>
            </div>
            <label class="speed-control" for="speed-2"><span>Speed</span><output id="speed-value-2">{{ speed_percent['motor2'] }}%</output></label>
            <input class="speed-slider" id="speed-2" type="range" min="10" max="100" step="1" value="{{ speed_percent['motor2'] }}" aria-label="Motor 2 speed" oninput="updateSpeedLabel(2, this.value)" onchange="setSpeed(2, this.value)">
            <label class="increment-control" for="increment-2"><span>Increment</span><output id="increment-value-2">{{ increments['motor2'] }} units</output></label>
            <input class="increment-slider" id="increment-2" type="range" min="10" max="500" step="10" value="{{ increments['motor2'] }}" aria-label="Motor 2 increment per press" oninput="updateIncrementLabel(2, this.value)" onchange="setIncrement(2, this.value)">
        </div>

        <!-- Motor 3 -->
        <div class="motor-card compact-control-card">
            <div class="motor-title">Motor 3 (Auxiliary)</div>
            <div class="btn-group">
                <button class="btn" onclick="fetch('/upward2')">UPWARD 2 ⬆️</button>
                <button class="btn" onclick="fetch('/downward2')">DOWNWARD 2 ⬇️</button>
            </div>
            <label class="speed-control" for="speed-3"><span>Speed</span><output id="speed-value-3">{{ speed_percent['motor3'] }}%</output></label>
            <input class="speed-slider" id="speed-3" type="range" min="10" max="100" step="1" value="{{ speed_percent['motor3'] }}" aria-label="Motor 3 speed" oninput="updateSpeedLabel(3, this.value)" onchange="setSpeed(3, this.value)">
            <label class="increment-control" for="increment-3"><span>Increment</span><output id="increment-value-3">{{ increments['motor3'] }} units</output></label>
            <input class="increment-slider" id="increment-3" type="range" min="10" max="400" step="10" value="{{ increments['motor3'] }}" aria-label="Motor 3 increment per press" oninput="updateIncrementLabel(3, this.value)" onchange="setIncrement(3, this.value)">
        </div>
        
        <!-- Motor 4 -->
        <div class="motor-card compact-control-card">
            <div class="motor-title">Motor 4 (Rotation 1)</div>
            <div class="btn-group">
                <button class="btn" onclick="fetch('/rot_clockwise')">CW 🔄</button>
                <button class="btn" onclick="fetch('/rot_counter_clockwise')">CCW 🔄</button>
            </div>
            <label class="speed-control" for="speed-4"><span>Speed</span><output id="speed-value-4">{{ speed_percent['motor4'] }}%</output></label>
            <input class="speed-slider" id="speed-4" type="range" min="10" max="100" step="1" value="{{ speed_percent['motor4'] }}" aria-label="Motor 4 speed" oninput="updateSpeedLabel(4, this.value)" onchange="setSpeed(4, this.value)">
            <label class="increment-control" for="increment-4"><span>Increment</span><output id="increment-value-4">{{ increments['motor4'] }} units</output></label>
            <input class="increment-slider" id="increment-4" type="range" min="10" max="200" step="10" value="{{ increments['motor4'] }}" aria-label="Motor 4 increment per press" oninput="updateIncrementLabel(4, this.value)" onchange="setIncrement(4, this.value)">
        </div>

        <!-- Angle 5 -->
        <div class="motor-card compact-control-card">
            <div class="motor-title">Angle 5 (Motors 5 + 6, opposite directions)</div>
            <div class="btn-group">
                <button class="btn" onclick="fetch('/rot_clockwise2')">CW 🔄</button>
                <button class="btn" onclick="fetch('/rot_counter_clockwise2')">CCW 🔄</button>
            </div>
            <label class="speed-control" for="speed-5"><span>Speed</span><output id="speed-value-5">{{ speed_percent['motor5'] }}%</output></label>
            <input class="speed-slider" id="speed-5" type="range" min="10" max="100" step="1" value="{{ speed_percent['motor5'] }}" aria-label="Angle 5 speed" oninput="updateSpeedLabel(5, this.value)" onchange="setSpeed(5, this.value)">
            <label class="increment-control" for="increment-5"><span>Increment</span><output id="increment-value-5">{{ increments['motor5'] }} units</output></label>
            <input class="increment-slider" id="increment-5" type="range" min="10" max="250" step="10" value="{{ increments['motor5'] }}" aria-label="Angle 5 increment per press" oninput="updateIncrementLabel(5, this.value)" onchange="setIncrement(5, this.value)">
        </div>
        
        <!-- Angle 6 -->
        <div class="motor-card compact-control-card">
            <div class="motor-title">Angle 6 (Motors 5 + 6, same direction)</div>
            <div class="btn-group">
                <button class="btn" onclick="fetch('/rot_clockwise3')">CW 🔄</button>
                <button class="btn" onclick="fetch('/rot_counter_clockwise3')">CCW 🔄</button>
            </div>
            <label class="speed-control" for="speed-6"><span>Speed</span><output id="speed-value-6">{{ speed_percent['motor6'] }}%</output></label>
            <input class="speed-slider" id="speed-6" type="range" min="10" max="100" step="1" value="{{ speed_percent['motor6'] }}" aria-label="Angle 6 speed" oninput="updateSpeedLabel(6, this.value)" onchange="setSpeed(6, this.value)">
            <label class="increment-control" for="increment-6"><span>Increment</span><output id="increment-value-6">{{ increments['motor6'] }} units</output></label>
            <input class="increment-slider" id="increment-6" type="range" min="10" max="250" step="10" value="{{ increments['motor6'] }}" aria-label="Angle 6 increment per press" oninput="updateIncrementLabel(6, this.value)" onchange="setIncrement(6, this.value)">
        </div>

                </section>
                <section class="claw-column" aria-label="Claw controls">
                    <div class="motor-card compact-control-card">
                        <div class="motor-title">Claw (PCA9685 Servo)</div>
                        <div class="btn-group">
                            <button class="btn" onclick="fetch('/open')">OPEN 🟢</button>
                            <button class="btn" onclick="fetch('/close')">CLOSE 🔴</button>
                        </div>
                        <label class="speed-control" for="speed-7"><span>Speed</span><output id="speed-value-7">{{ speed_percent['motor7'] }}%</output></label>
                        <input class="speed-slider" id="speed-7" type="range" min="10" max="100" step="1" value="{{ speed_percent['motor7'] }}" aria-label="Claw speed" oninput="updateSpeedLabel(7, this.value)" onchange="setSpeed(7, this.value)">
                        <label class="increment-control" for="increment-7"><span>Increment</span><output id="increment-value-7">{{ increments['motor7'] }}°</output></label>
                        <input class="increment-slider" id="increment-7" type="range" min="5" max="50" step="5" value="{{ increments['motor7'] }}" aria-label="Claw increment per press" oninput="updateIncrementLabel(7, this.value)" onchange="setIncrement(7, this.value)">
                    </div>
                </section>
            </div>
        </section>

        <section class="visual-card" aria-label="Robot visualizer">
            <div class="visual-heading">
                <h2>DH Robot Model &amp; Target Point</h2>
                <div class="visual-heading-actions">
                    <button class="visual-button secondary" type="button" onclick="loadRobotPose()">Refresh live pose</button>
                </div>
            </div>
            <div class="visual-grid">
                <div class="view-card"><h3>Top view · X / Y (Z collapsed)</h3><svg class="robot-view" id="view-top" viewBox="0 0 640 420" role="img" aria-label="Top view of the robot; vertical height is hidden"></svg></div>
                <div class="view-card"><h3>Front view · X / Z</h3><svg class="robot-view" id="view-front" viewBox="0 0 640 420" role="img" aria-label="Front view of the robot"></svg></div>
                <div class="view-card"><h3>Side view · Y / Z</h3><svg class="robot-view" id="view-side" viewBox="0 0 640 420" role="img" aria-label="Side view of the robot"></svg></div>
                <div class="view-card">
                    <div class="view-card-heading">
                        <h3>3D isometric view</h3>
                        <button class="visual-button secondary view-reset" id="reset-3d-view" type="button">Reset view</button>
                    </div>
                    <svg class="robot-view rotatable-view" id="view-3d" viewBox="0 0 640 420" role="img" tabindex="0" aria-label="Rotatable 3D view of the robot. Drag to rotate or focus and use the arrow keys."></svg>
                </div>
            </div>
            <p class="view-hint">Axis arrows show the positive base-frame directions. Drag the 3D view to rotate it, use arrow keys when it is focused, or select Reset view. Top view projects away Z, so joints at different heights can overlap. In the zero-angle reference pose, J2 and J3 share X/Y but are 260.986 mm apart in Z. The lines join DH frame origins; they are not the physical link surfaces or joint rotation axes. Use the front and side views to see vertical separation.</p>
            <div class="visual-legend" aria-label="Robot pose legend">
                <span class="legend-item"><span class="legend-swatch legend-current"></span>Current pose</span>
                <span class="legend-item"><span class="legend-swatch legend-predicted"></span>Predicted pose (not moved)</span>
                <span class="legend-item"><span class="legend-swatch legend-target"></span>Desired target</span>
            </div>
            <section class="segment-details" aria-label="DH segment details">
                <h3>DH parameter table: segment dimensions, offsets &amp; angles</h3>
                <div class="segment-table-scroll">
                    <table class="segment-table">
                        <thead>
                            <tr>
                                <th scope="col">Segment / joint</th>
                                <th scope="col">a (mm)</th>
                                <th scope="col">d offset (mm)</th>
                                <th scope="col">α (°)</th>
                                <th scope="col">θ offset (°)</th>
                                <th scope="col">Current q (°)</th>
                                <th scope="col">Preview q (°)</th>
                            </tr>
                        </thead>
                        <tbody id="segment-details-body"></tbody>
                    </table>
                </div>
                <p class="control-hint">Modified DH convention: a is link length, d is link offset, α is fixed twist, θ offset is the model offset, and q is the joint angle (DH θ = q + θ offset).</p>
            </section>
            <details class="calculation-details">
                <summary>Calculation formulas and numeric substitutions</summary>
                <div class="calculation-details-content" id="calculation-details-content">
                    <p>Preview a target to see the formulas populated with the current pose and requested values.</p>
                </div>
            </details>
            <p class="control-hint">Enter XYZ offsets from the live tool position. The preview can show over-limit poses with a warning; Cartesian jog still enforces the joint-change limit. Tool orientation may change. Preview only reads motor positions and never commands movement.</p>
            <form class="target-form" id="target-form">
                <label for="target-dx">ΔX (mm)<input id="target-dx" type="number" step="any" value="5" required></label>
                <label for="target-dy">ΔY (mm)<input id="target-dy" type="number" step="any" value="0" required></label>
                <label for="target-dz">ΔZ (mm)<input id="target-dz" type="number" step="any" value="0" required></label>
                <button class="visual-button" type="submit">Preview target pose</button>
            </form>
            <div class="visual-actions">
                <p class="target-status" id="target-status" role="status">No target preview.</p>
                <button class="visual-button secondary" id="clear-target" type="button">Clear target</button>
            </div>
        </section>

        <!-- Emergency Stop -->
        <button class="btn btn-stop" onclick="fetch('/stop')">EMERGENCY STOP 🛑</button>
    </div>
    <script>
        function updateSpeedLabel(motorId, value) {
            document.getElementById('speed-value-' + motorId).value = value + '%';
        }
        function setSpeed(motorId, value) {
            fetch('/speed?motor=' + motorId + '&value=' + value, { method: 'POST' })
                .then(response => {
                    if (!response.ok) {
                        return response.text().then(message => { throw new Error(message); });
                    }
                })
                .catch(error => alert('Unable to update speed: ' + error.message));
        }
        function updateIncrementLabel(motorId, value) {
            const unit = motorId === 7 ? '°' : ' units';
            document.getElementById('increment-value-' + motorId).value = value + unit;
        }
        function setIncrement(motorId, value) {
            fetch('/increment?motor=' + motorId + '&value=' + value, { method: 'POST' })
                .then(response => {
                    if (!response.ok) {
                        return response.text().then(message => { throw new Error(message); });
                    }
                })
                .catch(error => alert('Unable to update increment: ' + error.message));
        }
        function jogCartesian(axis, direction) {
            const step = document.getElementById('cartesian-step-' + axis).value;
            const query = new URLSearchParams({
                axis,
                direction: String(direction),
                step_mm: step
            });
            fetch('/cartesian-jog?' + query, { method: 'POST' })
                .then(async response => {
                    if (!response.ok) {
                        throw new Error(await response.text());
                    }
                })
                .catch(error => alert('Unable to jog Cartesian axis: ' + error.message));
        }
        function updateCartesianStepLabel(axis, value) {
            document.getElementById('cartesian-step-value-' + axis).value =
                value + ' mm';
            document.getElementById('cartesian-step-plus-' + axis).textContent = value;
            document.getElementById('cartesian-step-minus-' + axis).textContent = value;
        }
        function setCartesianIncrement(axis, value) {
            const query = new URLSearchParams({ axis, value });
            fetch('/cartesian-increment?' + query, { method: 'POST' })
                .then(async response => {
                    if (!response.ok) {
                        throw new Error(await response.text());
                    }
                })
                .catch(error => alert('Unable to update Cartesian increment: ' + error.message));
        }

        let armPoints = {{ reference_points|tojson }};
        let predictedArmPoints = null;
        let targetPoint = null;
        const dhParameters = {{ dh_parameters|tojson }};
        let currentJointDegrees = Array(6).fill(0);
        let predictedJointDegrees = null;
        const defaultCamera = {
            azimuth: Math.PI / 4,
            elevation: Math.atan(1 / Math.sqrt(2))
        };
        const camera = { ...defaultCamera };

        function projectIsometric([x, y, z]) {
            const cosAzimuth = Math.cos(camera.azimuth);
            const sinAzimuth = Math.sin(camera.azimuth);
            const rotatedX = cosAzimuth * x - sinAzimuth * y;
            const rotatedY = sinAzimuth * x + cosAzimuth * y;
            return [
                rotatedX,
                Math.cos(camera.elevation) * z
                    - Math.sin(camera.elevation) * rotatedY
            ];
        }

        function projectAxisDirection(axis, vector) {
            const [x, y] = projectIsometric(vector);
            return { axis, x, y };
        }

        const robotViews = [
            {
                id: 'view-top',
                project: ([x, y]) => [x, y],
                axes: 'X / Y',
                directions: [{ axis: 'X', x: 1, y: 0 }, { axis: 'Y', x: 0, y: 1 }]
            },
            {
                id: 'view-front',
                project: ([x, , z]) => [x, z],
                axes: 'X / Z',
                directions: [{ axis: 'X', x: 1, y: 0 }, { axis: 'Z', x: 0, y: 1 }]
            },
            {
                id: 'view-side',
                project: ([, y, z]) => [y, z],
                axes: 'Y / Z',
                directions: [{ axis: 'Y', x: 1, y: 0 }, { axis: 'Z', x: 0, y: 1 }]
            },
            {
                id: 'view-3d',
                project: projectIsometric,
                axes: 'isometric',
                directions: () => [
                    projectAxisDirection('X', [1, 0, 0]),
                    projectAxisDirection('Y', [0, 1, 0]),
                    projectAxisDirection('Z', [0, 0, 1])
                ]
            }
        ];
        function formatLivePoseStatus(xyz, jointDegrees) {
            const joints = jointDegrees
                .map((angle, index) => `J${index + 1} ${angle.toFixed(1)}°`)
                .join(' · ');
            return `Live pose · tool X ${xyz[0].toFixed(1)}, Y ${xyz[1].toFixed(1)}, Z ${xyz[2].toFixed(1)} mm\nJoint angles · ${joints}`;
        }

        function renderSegmentDetails() {
            document.getElementById('segment-details-body').innerHTML =
                dhParameters.map(([alpha, a, thetaOffset, d], index) => {
                    const predicted = predictedJointDegrees
                        ? predictedJointDegrees[index].toFixed(1)
                        : '—';
                    return `<tr>
                        <th scope="row">L${index + 1} / J${index + 1}</th>
                        <td>${a}</td>
                        <td>${d}</td>
                        <td>${alpha.toFixed(1)}</td>
                        <td>${thetaOffset.toFixed(1)}</td>
                        <td>${currentJointDegrees[index].toFixed(1)}</td>
                        <td>${predicted}</td>
                    </tr>`;
                }).join('');
        }

        function renderCalculationDetails(result, offset) {
            const content = document.getElementById('calculation-details-content');
            if (!result) {
                content.innerHTML =
                    '<p>Preview a target to see the formulas populated with the current pose and requested values.</p>';
                return;
            }

            const format = value => value.toFixed(2);
            const vector = values => `(${values.map(format).join(', ')})`;
            const jointChanges = result.joint_delta_degrees;
            const motorChanges = result.motor_rotation_changes;
            const motorLines = [
                ...jointChanges.slice(0, 4).map((delta, index) =>
                    `M${index + 1}: ΔM${index + 1} = s${index + 1} × G${index + 1} × Δq${index + 1} = (${result.motor_direction_signs[index]}) × (${format(result.joint_gear_ratios[index])}) × (${format(delta)}°) = ${format(motorChanges[index])}°`
                ),
                `M5: ΔM5 = s5 × G5 × (Δq5 + Δq6) = (${result.motor_direction_signs[4]}) × (${format(result.joint_gear_ratios[4])}) × (${format(jointChanges[4])}° + ${format(jointChanges[5])}°) = ${format(motorChanges[4])}°`,
                `M6: ΔM6 = s6 × G6 × (Δq6 − Δq5) = (${result.motor_direction_signs[5]}) × (${format(result.joint_gear_ratios[5])}) × (${format(jointChanges[5])}° − ${format(jointChanges[4])}°) = ${format(motorChanges[5])}°`
            ].join('\\n');
            const dhMatrices = dhParameters.map(
                ([alphaDegrees, a, thetaOffset, d], index) => {
                    const thetaDegrees =
                        result.predicted_joint_degrees[index] + thetaOffset;
                    const alpha = alphaDegrees * Math.PI / 180;
                    const theta = thetaDegrees * Math.PI / 180;
                    const ca = Math.cos(alpha), sa = Math.sin(alpha);
                    const ct = Math.cos(theta), st = Math.sin(theta);
                    const matrix = [
                        [ct, -st, 0, a],
                        [st * ca, ct * ca, -sa, -d * sa],
                        [st * sa, ct * sa, ca, d * ca],
                        [0, 0, 0, 1]
                    ];
                    const matrixText = matrix
                        .map(row => `[ ${row.map(format).join(', ')} ]`)
                        .join('\\n');
                    return `<section>
                        <h4>Link ${index + 1} / J${index + 1}: substituted DH transform</h4>
                        <p>α = ${format(alphaDegrees)}°, a = ${format(a)} mm, d = ${format(d)} mm; θ = q + θ offset = ${format(result.predicted_joint_degrees[index])}° + ${format(thetaOffset)}° = ${format(thetaDegrees)}°.</p>
                        <pre>T${index + 1} =\n${matrixText}</pre>
                    </section>`;
                }
            ).join('');

            content.innerHTML = `
                <section>
                    <h4>1. Cartesian target</h4>
                    <p>Formula: p<sub>target</sub> = p<sub>current</sub> + (ΔX, ΔY, ΔZ).</p>
                    <pre>${vector(result.target_xyz)} mm = ${vector(result.current_xyz)} mm + ${vector(offset)} mm</pre>
                </section>
                <section>
                    <h4>2. Inverse kinematics and joint changes</h4>
                    <p>Formula: q<sub>preview</sub> = IK<sub>XYZ</sub>(p<sub>target</sub>, q<sub>current</sub>); Δq = q<sub>preview</sub> − q<sub>current</sub>. The solver uses damped least squares: Δq<sub>k</sub> = J<sup>T</sup>(JJ<sup>T</sup> + λ<sup>2</sup>I)<sup>−1</sup>(p<sub>target</sub> − FK(q<sub>k</sub>)), iterated to 0.25 mm tolerance (λ = 0.05) with an 8° maximum step. Tool orientation is not constrained.</p>
                    <pre>q current (J1–J6) = ${vector(result.current_joint_degrees)}°
IK_XYZ(${vector(result.target_xyz)} mm, q current) = q preview ${vector(result.predicted_joint_degrees)}°
Δq = q preview − q current = ${vector(jointChanges)}°</pre>
                </section>
                <section>
                    <h4>3. Modified DH transforms for the preview pose</h4>
                    <p>Craig modified-DH order for each incoming table row: T<sub>i−1,i</sub> = R<sub>x</sub>(α<sub>i</sub>) T<sub>x</sub>(a<sub>i</sub>) R<sub>z</sub>(q<sub>i</sub> + θ offset<sub>i</sub>) T<sub>z</sub>(d<sub>i</sub>). Thus θ<sub>i</sub> = q<sub>i</sub> + θ offset<sub>i</sub>, and T<sub>0→6</sub> = T<sub>0,1</sub> × … × T<sub>5,6</sub>; the tool position is the translation column of T<sub>0→6</sub>.</p>
                    <pre>T(α,a,d,θ) =
[ cosθ       −sinθ       0       a       ]
[ cosα·sinθ   cosα·cosθ  −sinα  −d·sinα ]
[ sinα·sinθ   sinα·cosθ   cosα   d·cosα ]
[ 0            0           0      1       ]</pre>
                    ${dhMatrices}
                    <p>Resulting tool XYZ = ${vector(result.target_xyz)} mm.</p>
                </section>
                <section>
                    <h4>4. Motor shaft rotations</h4>
                    <p>For M1–M4: ΔM<sub>i</sub> = s<sub>i</sub>G<sub>i</sub>Δq<sub>i</sub>. For the differential wrist: ΔM5 = s5G5(Δq5 + Δq6); ΔM6 = s6G6(Δq6 − Δq5). Zero offsets cancel in the deltas. Results are motor-shaft degrees, not encoder ticks.</p>
                    <pre>${motorLines}</pre>
                </section>
            `;
        }

        function renderAxisDirections(view) {
            const originX = 570, originY = 96, arrowLength = 34;
            const axisColors = { X: '#ff3b30', Y: '#34a853', Z: '#007aff' };
            let drawing = '<g aria-label="Positive base-frame axis directions"><rect x="520" y="42" width="112" height="108" rx="8" fill="#ffffff" fill-opacity="0.94" stroke="#e5e5ea"/>';
            const directions = typeof view.directions === 'function'
                ? view.directions()
                : view.directions;
            directions.forEach(({ axis, x, y }) => {
                const screenX = x, screenY = -y;
                const magnitude = Math.hypot(screenX, screenY);
                const unitX = screenX / magnitude, unitY = screenY / magnitude;
                const endX = originX + unitX * arrowLength;
                const endY = originY + unitY * arrowLength;
                const baseX = endX - unitX * 7, baseY = endY - unitY * 7;
                const perpendicularX = -unitY * 4, perpendicularY = unitX * 4;
                const labelAnchor = unitX < -0.25 ? 'end' : unitX > 0.25 ? 'start' : 'middle';
                drawing += `<line x1="${originX}" y1="${originY}" x2="${endX}" y2="${endY}" stroke="${axisColors[axis]}" stroke-width="3"/>`;
                drawing += `<polygon points="${endX},${endY} ${baseX + perpendicularX},${baseY + perpendicularY} ${baseX - perpendicularX},${baseY - perpendicularY}" fill="${axisColors[axis]}"/>`;
                drawing += `<text x="${endX + unitX * 9}" y="${endY + unitY * 9}" fill="${axisColors[axis]}" font-size="13" font-weight="700" text-anchor="${labelAnchor}" dominant-baseline="middle">+${axis}</text>`;
            });
            drawing += `<circle cx="${originX}" cy="${originY}" r="3" fill="#1c1c1e"/></g>`;
            return drawing;
        }

        function renderRobotViews() {
            robotViews.forEach(view => {
                const svg = document.getElementById(view.id);
                const projectedArm = armPoints.map(view.project);
                const projectedPrediction = predictedArmPoints
                    ? predictedArmPoints.map(view.project)
                    : null;
                const projectedTarget = targetPoint ? view.project(targetPoint) : null;
                const allPoints = [
                    ...projectedArm,
                    ...(projectedPrediction || []),
                    ...(projectedTarget ? [projectedTarget] : [])
                ];
                const xs = allPoints.map(point => point[0]);
                const ys = allPoints.map(point => point[1]);
                const minX = Math.min(...xs), maxX = Math.max(...xs);
                const minY = Math.min(...ys), maxY = Math.max(...ys);
                const spanX = Math.max(maxX - minX, 1);
                const spanY = Math.max(maxY - minY, 1);
                const padding = 48;
                const scale = Math.min((640 - padding * 2) / spanX, (420 - padding * 2) / spanY);
                const centerX = (minX + maxX) / 2;
                const centerY = (minY + maxY) / 2;
                const screenPoint = ([x, y]) => [
                    320 + (x - centerX) * scale,
                    210 - (y - centerY) * scale
                ];
                const screenArm = projectedArm.map(screenPoint);
                const pointsAttribute = screenArm.map(point => point.join(',')).join(' ');
                let drawing = '<rect x="0" y="0" width="640" height="420" rx="8" fill="#fafafa"/>';
                for (let index = 1; index < 10; index++) {
                    const x = index * 64, y = index * 42;
                    drawing += `<path d="M ${x} 0 V 420 M 0 ${y} H 640" stroke="#eeeeF2" stroke-width="1"/>`;
                }
                drawing += `<polyline points="${pointsAttribute}" fill="none" stroke="#007aff" stroke-width="10" stroke-linecap="round" stroke-linejoin="round"/>`;
                screenArm.forEach((point, index) => {
                    const radius = index === 0 ? 9 : 7;
                    drawing += `<circle cx="${point[0]}" cy="${point[1]}" r="${radius}" fill="${index === 0 ? '#1c1c1e' : '#ffffff'}" stroke="#007aff" stroke-width="4"/>`;
                });
                if (projectedPrediction) {
                    const screenPrediction = projectedPrediction.map(screenPoint);
                    const predictedAttribute = screenPrediction.map(point => point.join(',')).join(' ');
                    drawing += `<polyline points="${predictedAttribute}" fill="none" stroke="#34c759" stroke-width="8" stroke-linecap="round" stroke-linejoin="round" stroke-dasharray="12 6"/>`;
                    screenPrediction.forEach((point, index) => {
                        drawing += `<circle cx="${point[0]}" cy="${point[1]}" r="${index === 0 ? 8 : 6}" fill="#ffffff" stroke="#34c759" stroke-width="4"/>`;
                    });
                }
                const jointLabelOffsets = [
                    [10, -12], [10, 18], [10, -12],
                    [-10, 18], [10, -12], [-10, 18]
                ];
                screenArm.slice(1).forEach((point, index) => {
                    const [offsetX, offsetY] = jointLabelOffsets[index];
                    const anchor = offsetX < 0 ? 'end' : 'start';
                    drawing += `<text x="${point[0] + offsetX}" y="${point[1] + offsetY}" fill="#0056b3" font-size="14" font-weight="700" text-anchor="${anchor}" dominant-baseline="middle" paint-order="stroke" stroke="#fafafa" stroke-width="4" stroke-linejoin="round">J${index + 1}</text>`;
                });
                if (projectedTarget) {
                    const target = screenPoint(projectedTarget);
                    const tool = screenArm[screenArm.length - 1];
                    drawing += `<line x1="${tool[0]}" y1="${tool[1]}" x2="${target[0]}" y2="${target[1]}" stroke="#ff9500" stroke-width="2" stroke-dasharray="7 6"/>`;
                    drawing += `<circle cx="${target[0]}" cy="${target[1]}" r="10" fill="#ff3b30" stroke="#ffffff" stroke-width="3"/>`;
                    drawing += `<path d="M ${target[0] - 15} ${target[1]} H ${target[0] + 15} M ${target[0]} ${target[1] - 15} V ${target[1] + 15}" stroke="#ff3b30" stroke-width="2"/>`;
                }
                drawing += renderAxisDirections(view);
                drawing += `<text x="14" y="402" fill="#636366" font-size="13">${view.axes} · mm</text>`;
                svg.innerHTML = drawing;
            });
        }

        const rotatableView = document.getElementById('view-3d');
        let orbitDrag = null;
        const minimumElevation = 0.08;
        const maximumElevation = Math.PI / 2 - minimumElevation;
        const radiansPerPixel = 0.01;

        rotatableView.addEventListener('pointerdown', event => {
            if (event.pointerType === 'mouse' && event.button !== 0) {
                return;
            }
            orbitDrag = {
                pointerId: event.pointerId,
                x: event.clientX,
                y: event.clientY
            };
            rotatableView.setPointerCapture(event.pointerId);
            rotatableView.classList.add('is-dragging');
            event.preventDefault();
        });

        rotatableView.addEventListener('pointermove', event => {
            if (!orbitDrag || event.pointerId !== orbitDrag.pointerId) {
                return;
            }
            const deltaX = event.clientX - orbitDrag.x;
            const deltaY = event.clientY - orbitDrag.y;
            orbitDrag.x = event.clientX;
            orbitDrag.y = event.clientY;
            camera.azimuth += deltaX * radiansPerPixel;
            camera.elevation = Math.max(
                minimumElevation,
                Math.min(
                    maximumElevation,
                    camera.elevation + deltaY * radiansPerPixel
                )
            );
            renderRobotViews();
        });

        function finishOrbitDrag(event) {
            if (!orbitDrag || event.pointerId !== orbitDrag.pointerId) {
                return;
            }
            orbitDrag = null;
            rotatableView.classList.remove('is-dragging');
        }

        rotatableView.addEventListener('pointerup', finishOrbitDrag);
        rotatableView.addEventListener('pointercancel', finishOrbitDrag);
        rotatableView.addEventListener('keydown', event => {
            const rotationStep = Math.PI / 24;
            if (event.key === 'ArrowLeft') {
                camera.azimuth -= rotationStep;
            } else if (event.key === 'ArrowRight') {
                camera.azimuth += rotationStep;
            } else if (event.key === 'ArrowUp') {
                camera.elevation = Math.min(
                    maximumElevation,
                    camera.elevation + rotationStep
                );
            } else if (event.key === 'ArrowDown') {
                camera.elevation = Math.max(
                    minimumElevation,
                    camera.elevation - rotationStep
                );
            } else {
                return;
            }
            event.preventDefault();
            renderRobotViews();
        });
        document.getElementById('reset-3d-view').addEventListener('click', () => {
            camera.azimuth = defaultCamera.azimuth;
            camera.elevation = defaultCamera.elevation;
            renderRobotViews();
            rotatableView.focus();
        });

        async function loadRobotPose() {
            const status = document.getElementById('pose-status');
            status.textContent = 'Reading live robot pose…';
            predictedArmPoints = null;
            predictedJointDegrees = null;
            targetPoint = null;
            const targetStatus = document.getElementById('target-status');
            targetStatus.classList.remove('warning');
            targetStatus.textContent = 'No target preview.';
            renderCalculationDetails(null);
            renderSegmentDetails();
            renderRobotViews();
            try {
                const response = await fetch('/robot-state');
                const result = await response.json();
                if (!response.ok) {
                    throw new Error(result.error || 'Unable to read robot pose');
                }
                armPoints = result.points;
                currentJointDegrees = result.joint_degrees;
                renderSegmentDetails();
                status.textContent = formatLivePoseStatus(
                    result.xyz,
                    result.joint_degrees
                );
                renderRobotViews();
                return true;
            } catch (error) {
                status.textContent = `Reference pose shown; live pose unavailable: ${error.message}`;
                return false;
            }
        }

        async function calibrateZeroPose() {
            if (!window.confirm(
                'First align all joints to the DH zero reference pose. This action only reads encoder positions; it will not move the motors. Capture this pose as zero?'
            )) {
                return;
            }
            const status = document.getElementById('pose-status');
            status.textContent = 'Capturing DH zero from encoder readings; motors will not move…';
            try {
                const response = await fetch('/calibrate-zero', { method: 'POST' });
                const result = await response.json();
                if (!response.ok) {
                    throw new Error(result.error || 'Unable to capture DH zero');
                }
                armPoints = result.points;
                currentJointDegrees = result.joint_degrees;
                predictedArmPoints = null;
                predictedJointDegrees = null;
                targetPoint = null;
                document.getElementById('target-status').textContent =
                    'No target preview.';
                document.getElementById('target-status').classList.remove('warning');
                renderCalculationDetails(null);
                renderSegmentDetails();
                status.textContent =
                    `DH zero captured for this run; no motors moved. ${formatLivePoseStatus(result.xyz, result.joint_degrees)}`;
                renderRobotViews();
            } catch (error) {
                status.textContent = `Unable to capture DH zero: ${error.message}`;
            }
        }

        document.getElementById('target-form').addEventListener('submit', async event => {
            event.preventDefault();
            const targetStatus = document.getElementById('target-status');
            targetStatus.classList.remove('warning');
            const offset = ['dx', 'dy', 'dz'].map(axis => Number(document.getElementById('target-' + axis).value));
            if (!offset.every(Number.isFinite)) {
                targetStatus.textContent = 'Enter finite offsets for ΔX, ΔY, and ΔZ.';
                return;
            }
            predictedArmPoints = null;
            predictedJointDegrees = null;
            targetPoint = null;
            renderCalculationDetails(null);
            renderSegmentDetails();
            renderRobotViews();
            targetStatus.textContent = 'Calculating predicted arm pose…';
            const query = new URLSearchParams({
                dx: String(offset[0]),
                dy: String(offset[1]),
                dz: String(offset[2])
            });
            try {
                const response = await fetch('/cartesian-preview?' + query, { method: 'POST' });
                const result = await response.json();
                if (!response.ok) {
                    throw new Error(result.error || 'Unable to calculate target pose');
                }
                armPoints = result.current_points;
                predictedArmPoints = result.predicted_points;
                targetPoint = result.target_xyz;
                currentJointDegrees = result.current_joint_degrees;
                predictedJointDegrees = result.predicted_joint_degrees;
                renderCalculationDetails(result, offset);
                renderSegmentDetails();
                document.getElementById('pose-status').textContent =
                    formatLivePoseStatus(
                        result.current_xyz,
                        result.current_joint_degrees
                    );
                const targetText = result.target_xyz.map(value => value.toFixed(1)).join(', ');
                const jointChanges = result.joint_delta_degrees.map(value => value.toFixed(1)).join(', ');
                const motorRotations = result.motor_rotation_changes
                    .map((degrees, index) => `M${index + 1} ${degrees.toFixed(1)}°`)
                    .join(', ');
                const previewSummary =
                    `Predicted target XYZ (${targetText}) mm; joint Δ° (J1–J6): (${jointChanges}); motor-shaft Δ°: ${motorRotations}. M5/M6 form the differential wrist pair. Preview only; no motors moved.`;
                const violations = result.joint_limit_violations || [];
                if (violations.length) {
                    const details = violations
                        .map(({ joint, delta_degrees, limit_degrees }) =>
                            `J${joint} ${delta_degrees.toFixed(2)}° (limit ±${limit_degrees.toFixed(2)}°)`
                        )
                        .join('; ');
                    targetStatus.classList.add('warning');
                    targetStatus.textContent =
                        `WARNING — over joint limit: ${details}. ${previewSummary}`;
                } else {
                    targetStatus.textContent = previewSummary;
                }
                renderRobotViews();
            } catch (error) {
                predictedArmPoints = null;
                predictedJointDegrees = null;
                targetPoint = null;
                renderCalculationDetails(null);
                renderSegmentDetails();
                targetStatus.classList.remove('warning');
                targetStatus.textContent = `Unable to preview target: ${error.message}`;
                renderRobotViews();
            }
        });

        document.getElementById('clear-target').addEventListener('click', () => {
            predictedArmPoints = null;
            predictedJointDegrees = null;
            targetPoint = null;
            renderCalculationDetails(null);
            const targetStatus = document.getElementById('target-status');
            targetStatus.classList.remove('warning');
            targetStatus.textContent = 'No target preview.';
            renderSegmentDetails();
            renderRobotViews();
        });

        renderSegmentDetails();
        renderRobotViews();
    </script>
</body>
</html>
"""

def init_pca9685_servo():
    """Initializes the gripper servo on PCA9685 channel 15."""
    global servo_kit
    try:
        servo_kit = ServoKit(channels=16, address=0x40)
        servo_kit.servo[SERVO_CHANNEL].set_pulse_width_range(1000, 2000)
        servo_kit.servo[SERVO_CHANNEL].actuation_range = 180
        servo_kit.servo[SERVO_CHANNEL].angle = current_servo_angle
    except Exception as error:
        log_event(
            "motor",
            "LOW",
            f"PCA9685 gripper initialization failed: {error}",
            severity=logging.ERROR,
        )
        raise


async def init_motor_async():
    """Initialise le matériel CAN dans la boucle asynchrone"""
    global can_if, motor1, motor2, motor3, motor4, motor5, motor6
    log_event("motor", "LOW", "Initializing Linux SocketCAN interface")
    can_if = CANInterface(
        use_simulator=False,
        interface_type="socketcan",
        channel="can0",
        bitrate=500000
    )
    try:
        log_event("motor", "MEDIUM", "Connecting to SocketCAN channel can0")
        await can_if.connect()
        log_event("motor", "LOW", "SocketCAN channel can0 connected")
    except Exception as hardware_error:
        log_event(
            "motor",
            "LOW",
            f"SocketCAN connection failed: {hardware_error}",
            severity=logging.ERROR,
        )
        return False

    kin = RotaryKinematics(steps_per_revolution=const.ENCODER_PULSES_PER_REVOLUTION)
    motor1 = Axis(can_if, motor_can_id=1, name="MKS_Motor_1", kinematics=kin)
    motor2 = Axis(can_if, motor_can_id=2, name="MKS_Motor_2", kinematics=kin)
    motor3 = Axis(can_if, motor_can_id=3, name="MKS_Motor_3", kinematics=kin)
    motor4 = Axis(can_if, motor_can_id=4, name="MKS_Motor_4", kinematics=kin)
    motor5 = Axis(can_if, motor_can_id=5, name="MKS_Motor_5", kinematics=kin)
    motor6 = Axis(can_if, motor_can_id=6, name="MKS_Motor_6", kinematics=kin)

    try:
        log_event("motor", "LOW", "Initializing and enabling six motor axes")
        await motor1.initialize(calibrate=False, home=False)
        await motor1.enable_motor()
        
        await motor2.initialize(calibrate=False, home=False)
        await motor2.enable_motor()
        
        await motor3.initialize(calibrate=False, home=False)
        await motor3.enable_motor()

        await motor4.initialize(calibrate=False, home=False)
        await motor4.enable_motor()

        await motor5.initialize(calibrate=False, home=False)
        await motor5.enable_motor()

        await motor6.initialize(calibrate=False, home=False)
        await motor6.enable_motor()
        
        log_event("motor", "LOW", "All six motor axes initialized")
        return True
    except Exception as e:
        log_event(
            "motor",
            "LOW",
            f"Motor initialization failed: {e}",
            severity=logging.ERROR,
        )
        return False

def start_asyncio_loop():
    """Démarre une boucle asyncio en arrière-plan dans un thread séparé"""
    global motor_loop
    motor_loop = asyncio.new_event_loop()
    asyncio.set_event_loop(motor_loop)
    success = motor_loop.run_until_complete(init_motor_async())
    if not success:
        log_event(
            "server",
            "LOW",
            "Motor initialization failed; the web server will start without motor control",
            severity=logging.WARNING,
        )
    motor_loop.run_forever()

@app.route('/')
def index():
    return render_template_string(
        HTML_TEMPLATE,
        speed_percent=speed_percent,
        increments=increments,
        cartesian_step_min_mm=CARTESIAN_STEP_MIN_MM,
        cartesian_step_max_mm=CARTESIAN_STEP_MAX_MM,
        cartesian_increments_mm=cartesian_increments_mm,
        reference_points=forward_kinematics_points((0.0,) * 6),
        dh_parameters=DH_PARAMETERS,
    )

@app.route('/speed', methods=['POST'])
def set_motor_speed():
    motor_num = request.args.get('motor')
    try:
        value = int(request.args.get('value', ''))
    except ValueError:
        return "Speed must be an integer from 10 to 100", 400

    motor_key = f"motor{motor_num}"
    if motor_key not in speed_percent:
        return "Invalid motor ID", 400
    if not 10 <= value <= 100:
        return "Speed must be between 10 and 100", 400

    speed_percent[motor_key] = value
    log_event("server", "MEDIUM", f"{motor_key} speed set to {value}%")
    return f"{motor_key} speed set to {value}%", 200

@app.route('/increment', methods=['POST'])
def set_motor_increment():
    motor_num = request.args.get('motor')
    try:
        value = int(request.args.get('value', ''))
    except ValueError:
        return "Increment must be a whole number", 400

    motor_key = f"motor{motor_num}"
    if motor_key not in increments:
        return "Invalid motor ID", 400

    minimum = 5 if motor_key == "motor7" else 10
    step = 5 if motor_key == "motor7" else 10
    maximum = INCREMENT_DEFAULTS[motor_key]
    if value < minimum or value > maximum or (value - minimum) % step:
        return f"Increment must be between {minimum} and {maximum} in steps of {step}", 400

    increments[motor_key] = value
    log_event("server", "MEDIUM", f"{motor_key} increment set to {value}")
    return f"{motor_key} increment set to {value}", 200

async def read_cartesian_motor_positions():
    return await asyncio.gather(
        motor1.get_current_position_user(),
        motor2.get_current_position_user(),
        motor3.get_current_position_user(),
        motor4.get_current_position_user(),
        motor5.get_current_position_user(),
        motor6.get_current_position_user(),
    )


@app.route('/robot-state')
def robot_state():
    log_event("server", "HIGH", "Reading live robot pose")
    motors = (motor1, motor2, motor3, motor4, motor5, motor6)
    if any(motor is None for motor in motors) or motor_loop is None:
        log_event(
            "motor",
            "LOW",
            "Live pose requested before motor control was initialized",
            severity=logging.WARNING,
        )
        return jsonify(error="Arm motors are not initialized"), 409
    if (
        any(sign not in (-1, 1) for sign in MOTOR_DIRECTION_SIGNS)
        or JOINT_ZERO_OFFSETS_DEGREES is None
        or len(JOINT_ZERO_OFFSETS_DEGREES) != 6
    ):
        log_event(
            "calculations",
            "LOW",
            "Live pose unavailable: joint calibration is incomplete",
            severity=logging.WARNING,
        )
        return jsonify(
            error="Align the arm to DH zero and use Capture DH zero before displaying the live pose"
        ), 409

    with cartesian_lock:
        try:
            future_positions = asyncio.run_coroutine_threadsafe(
                read_cartesian_motor_positions(),
                motor_loop,
            )
            motor_positions = future_positions.result()
            joint_degrees = joint_angles_from_motor_positions(motor_positions)
            joint_radians = tuple(math.radians(angle) for angle in joint_degrees)
            points = forward_kinematics_points(joint_radians)
            log_event(
                "calculations",
                "HIGH",
                f"Live pose joints={tuple(round(angle, 2) for angle in joint_degrees)} deg, "
                f"tool_xyz={tuple(round(value, 2) for value in points[-1])} mm",
            )
            return jsonify(
                points=points,
                xyz=points[-1],
                joint_degrees=joint_degrees,
            )
        except Exception as error:
            log_event(
                "motor",
                "LOW",
                f"Unable to read live robot pose: {error}",
                severity=logging.ERROR,
            )
            return jsonify(error=f"Unable to read live robot pose: {error}"), 500


def joint_angles_from_motor_positions(motor_positions, zero_offsets_degrees=None):
    if len(motor_positions) != 6:
        raise ValueError("Exactly six motor positions are required")
    if any(sign not in (-1, 1) for sign in MOTOR_DIRECTION_SIGNS):
        raise ValueError(
            "Set MOTOR_DIRECTION_SIGNS to 1 or -1 for each motor after calibration"
        )
    zero_offsets = (
        JOINT_ZERO_OFFSETS_DEGREES
        if zero_offsets_degrees is None
        else zero_offsets_degrees
    )
    if (
        zero_offsets is None
        or len(zero_offsets) != 6
    ):
        raise ValueError(
            "Capture the six joint offsets with the arm aligned to DH zero"
        )

    signed_motor_angles = [
        position * sign / gear_ratio
        for position, sign, gear_ratio in zip(
            motor_positions, MOTOR_DIRECTION_SIGNS, JOINT_GEAR_RATIOS
        )
    ]
    joint_angles = (
        signed_motor_angles[0] + zero_offsets[0],
        signed_motor_angles[1] + zero_offsets[1],
        signed_motor_angles[2] + zero_offsets[2],
        signed_motor_angles[3] + zero_offsets[3],
        (signed_motor_angles[4] - signed_motor_angles[5]) / 2.0
        + zero_offsets[4],
        (signed_motor_angles[4] + signed_motor_angles[5]) / 2.0
        + zero_offsets[5],
    )
    log_event(
        "motor",
        "HIGH",
        f"Motor positions={tuple(round(value, 2) for value in motor_positions)}; "
        f"joint angles={tuple(round(value, 2) for value in joint_angles)} deg",
    )
    return joint_angles


@app.route('/calibrate-zero', methods=['POST'])
def calibrate_zero_pose():
    global JOINT_ZERO_OFFSETS_DEGREES
    motors = (motor1, motor2, motor3, motor4, motor5, motor6)
    if any(motor is None for motor in motors) or motor_loop is None:
        return jsonify(error="Arm motors are not initialized"), 409
    if any(sign not in (-1, 1) for sign in MOTOR_DIRECTION_SIGNS):
        return jsonify(error="Motor direction signs must be calibrated first"), 409

    with cartesian_lock:
        try:
            future_positions = asyncio.run_coroutine_threadsafe(
                read_cartesian_motor_positions(),
                motor_loop,
            )
            motor_positions = future_positions.result()
            uncalibrated_angles = joint_angles_from_motor_positions(
                motor_positions,
                zero_offsets_degrees=(0.0,) * 6,
            )
            JOINT_ZERO_OFFSETS_DEGREES = tuple(
                -angle for angle in uncalibrated_angles
            )
            joint_degrees = joint_angles_from_motor_positions(motor_positions)
            joint_radians = tuple(math.radians(angle) for angle in joint_degrees)
            points = forward_kinematics_points(joint_radians)
            log_event(
                "calculations",
                "LOW",
                f"Captured DH zero offsets={tuple(round(value, 3) for value in JOINT_ZERO_OFFSETS_DEGREES)} degrees",
            )
            return jsonify(
                zero_offsets_degrees=JOINT_ZERO_OFFSETS_DEGREES,
                joint_degrees=joint_degrees,
                points=points,
                xyz=points[-1],
            )
        except Exception as error:
            log_event(
                "motor",
                "LOW",
                f"Unable to capture DH zero pose: {error}",
                severity=logging.ERROR,
            )
            return jsonify(error=f"Unable to capture DH zero pose: {error}"), 500


def motor_positions_for_joint_angles(joint_angles):
    if len(joint_angles) != 6:
        raise ValueError("Exactly six joint angles are required")
    if (
        JOINT_ZERO_OFFSETS_DEGREES is None
        or len(JOINT_ZERO_OFFSETS_DEGREES) != 6
        or any(sign not in (-1, 1) for sign in MOTOR_DIRECTION_SIGNS)
    ):
        raise ValueError("Cartesian motor calibration is incomplete")
    relative_angles = tuple(
        angle - zero_offset
        for angle, zero_offset in zip(joint_angles, JOINT_ZERO_OFFSETS_DEGREES)
    )
    motor_positions = (
        relative_angles[0] * MOTOR_DIRECTION_SIGNS[0] * JOINT_GEAR_RATIOS[0],
        relative_angles[1] * MOTOR_DIRECTION_SIGNS[1] * JOINT_GEAR_RATIOS[1],
        relative_angles[2] * MOTOR_DIRECTION_SIGNS[2] * JOINT_GEAR_RATIOS[2],
        relative_angles[3] * MOTOR_DIRECTION_SIGNS[3] * JOINT_GEAR_RATIOS[3],
        (relative_angles[4] + relative_angles[5])
        * MOTOR_DIRECTION_SIGNS[4]
        * JOINT_GEAR_RATIOS[4],
        (relative_angles[5] - relative_angles[4])
        * MOTOR_DIRECTION_SIGNS[5]
        * JOINT_GEAR_RATIOS[5],
    )
    log_event(
        "calculations",
        "HIGH",
        f"Target joint angles={tuple(round(value, 2) for value in joint_angles)} deg; "
        f"target motor positions={tuple(round(value, 2) for value in motor_positions)}",
    )
    return motor_positions


def calculate_cartesian_target(
    current_joint_radians,
    target_xyz,
    *,
    enforce_joint_change_limit=True,
):
    target_joint_radians = inverse_kinematics_xyz(
        target_xyz,
        current_joint_radians,
        max_joint_change_degrees=MAX_CARTESIAN_JOINT_CHANGE_DEGREES,
        enforce_joint_change_limit=enforce_joint_change_limit,
    )
    target_joint_degrees = tuple(
        math.degrees(angle) for angle in target_joint_radians
    )
    target_motor_positions = motor_positions_for_joint_angles(target_joint_degrees)
    predicted_points = forward_kinematics_points(target_joint_radians)
    return target_joint_radians, target_motor_positions, predicted_points


async def move_cartesian_joints(target_motor_positions):
    motors = (motor1, motor2, motor3, motor4, motor5, motor6)
    moves = (
        motor.move_to_position_abs_user(
            target_position,
            speed_user=(
                CARTESIAN_JOINT_SPEED_DEG_PER_SEC
                * JOINT_GEAR_RATIOS[index]
                * speed_percent[f"motor{index + 1}"]
                / 100.0
            ),
            wait=True,
        )
        for index, (motor, target_position) in enumerate(
            zip(motors, target_motor_positions)
        )
    )
    await asyncio.gather(*moves)


@app.route('/cartesian-preview', methods=['POST'])
def cartesian_preview():
    try:
        offset = tuple(
            float(request.args.get(axis, ""))
            for axis in ("dx", "dy", "dz")
        )
    except ValueError:
        return jsonify(error="XYZ offsets must be numeric"), 400
    if not all(math.isfinite(value) for value in offset):
        return jsonify(error="XYZ offsets must be finite"), 400

    motors = (motor1, motor2, motor3, motor4, motor5, motor6)
    if any(motor is None for motor in motors) or motor_loop is None:
        log_event(
            "motor",
            "LOW",
            "Cartesian preview rejected: motor control is not initialized",
            severity=logging.WARNING,
        )
        return jsonify(error="Arm motors are not initialized"), 409
    if (
        any(sign not in (-1, 1) for sign in MOTOR_DIRECTION_SIGNS)
        or JOINT_ZERO_OFFSETS_DEGREES is None
        or len(JOINT_ZERO_OFFSETS_DEGREES) != 6
    ):
        log_event(
            "calculations",
            "LOW",
            "Cartesian preview rejected: joint calibration is incomplete",
            severity=logging.WARNING,
        )
        return jsonify(
            error="Align the arm to DH zero and use Capture DH zero before previewing"
        ), 409

    log_event(
        "calculations",
        "MEDIUM",
        f"Cartesian preview requested for offset {offset} mm",
    )
    with cartesian_lock:
        try:
            future_positions = asyncio.run_coroutine_threadsafe(
                read_cartesian_motor_positions(),
                motor_loop,
            )
            motor_positions = future_positions.result()
            joint_degrees = joint_angles_from_motor_positions(motor_positions)
            current_joint_radians = tuple(
                math.radians(angle) for angle in joint_degrees
            )
            current_xyz = forward_kinematics(current_joint_radians)
            target_xyz = tuple(
                current_xyz[axis] + offset[axis] for axis in range(3)
            )
            (
                target_joint_radians,
                target_motor_positions,
                predicted_points,
            ) = calculate_cartesian_target(
                current_joint_radians,
                target_xyz,
                enforce_joint_change_limit=False,
            )
            target_joint_degrees = tuple(
                math.degrees(angle) for angle in target_joint_radians
            )
            joint_delta_degrees = tuple(
                target - current
                for target, current in zip(target_joint_degrees, joint_degrees)
            )
            motor_rotation_changes = tuple(
                target - current
                for target, current in zip(target_motor_positions, motor_positions)
            )
            joint_limit_violations = [
                {
                    "joint": index + 1,
                    "delta_degrees": delta,
                    "limit_degrees": MAX_CARTESIAN_JOINT_CHANGE_DEGREES,
                }
                for index, delta in enumerate(joint_delta_degrees)
                if abs(delta) > MAX_CARTESIAN_JOINT_CHANGE_DEGREES + 1e-9
            ]
            if joint_limit_violations:
                details = "; ".join(
                    f"J{violation['joint']} {violation['delta_degrees']:.2f}° "
                    f"(limit ±{violation['limit_degrees']:.2f}°)"
                    for violation in joint_limit_violations
                )
                log_event(
                    "calculations",
                    "LOW",
                    f"Cartesian preview exceeds joint motion limit: {details}",
                    severity=logging.WARNING,
                )
            log_event(
                "calculations",
                "HIGH",
                f"Preview current XYZ={tuple(round(value, 2) for value in current_xyz)} mm; "
                f"target XYZ={tuple(round(value, 2) for value in target_xyz)} mm; "
                f"joint changes={tuple(round(value, 2) for value in joint_delta_degrees)} deg; "
                f"motor shaft changes={tuple(round(value, 2) for value in motor_rotation_changes)} deg",
            )
            return jsonify(
                current_points=forward_kinematics_points(current_joint_radians),
                predicted_points=predicted_points,
                current_xyz=current_xyz,
                current_joint_degrees=joint_degrees,
                predicted_joint_degrees=target_joint_degrees,
                target_xyz=target_xyz,
                joint_delta_degrees=joint_delta_degrees,
                motor_rotation_changes=motor_rotation_changes,
                motor_direction_signs=MOTOR_DIRECTION_SIGNS,
                joint_gear_ratios=JOINT_GEAR_RATIOS,
                joint_limit_violations=joint_limit_violations,
            )
        except ValueError as error:
            log_event(
                "calculations",
                "LOW",
                f"Cartesian preview rejected: {error}",
                severity=logging.WARNING,
            )
            return jsonify(error=str(error)), 422
        except Exception as error:
            log_event(
                "motor",
                "LOW",
                f"Cartesian preview failed: {error}",
                severity=logging.ERROR,
            )
            return jsonify(error=f"Unable to calculate preview: {error}"), 500


def parse_cartesian_step_mm(value):
    try:
        step_mm = int(value)
    except (TypeError, ValueError):
        return None
    if not CARTESIAN_STEP_MIN_MM <= step_mm <= CARTESIAN_STEP_MAX_MM:
        return None
    return step_mm


@app.route('/cartesian-increment', methods=['POST'])
def set_cartesian_increment():
    axis = request.args.get('axis')
    if axis not in cartesian_increments_mm:
        return "Invalid Cartesian axis", 400
    step_mm = parse_cartesian_step_mm(request.args.get('value'))
    if step_mm is None:
        return "Cartesian step must be a whole number from 1 to 200 mm", 400
    cartesian_increments_mm[axis] = step_mm
    return f"Set tool {axis.upper()} increment to {step_mm} mm", 200


@app.route('/cartesian-jog', methods=['POST'])
def cartesian_jog():
    axis = request.args.get('axis')
    try:
        direction = int(request.args.get('direction', ''))
    except ValueError:
        return "Direction must be 1 or -1", 400

    axis_indices = {"x": 0, "y": 1, "z": 2}
    if axis not in axis_indices:
        return "Invalid Cartesian axis", 400
    if direction not in (-1, 1):
        return "Direction must be 1 or -1", 400
    step_mm = parse_cartesian_step_mm(
        request.args.get("step_mm", str(cartesian_increments_mm[axis]))
    )
    if step_mm is None:
        return "Cartesian step must be a whole number from 1 to 200 mm", 400
    cartesian_increments_mm[axis] = step_mm

    if (
        any(sign not in (-1, 1) for sign in MOTOR_DIRECTION_SIGNS)
        or JOINT_ZERO_OFFSETS_DEGREES is None
        or len(JOINT_ZERO_OFFSETS_DEGREES) != 6
    ):
        log_event(
            "calculations",
            "LOW",
            "Cartesian jog rejected: joint calibration is incomplete",
            severity=logging.WARNING,
        )
        return (
            "Align the arm to DH zero and use Capture DH zero before Cartesian motion",
            409,
        )
    if any(motor is None for motor in (motor1, motor2, motor3, motor4, motor5, motor6)):
        log_event(
            "motor",
            "LOW",
            "Cartesian jog rejected: one or more motor axes are not initialized",
            severity=logging.ERROR,
        )
        return "Arm motors are not initialized", 500
    if motor_loop is None:
        log_event(
            "server",
            "LOW",
            "Cartesian jog rejected: motor control loop is not initialized",
            severity=logging.ERROR,
        )
        return "Motor control loop is not initialized", 500

    log_event(
        "calculations",
        "MEDIUM",
        f"Cartesian jog requested: {axis.upper()} {direction * step_mm} mm",
    )
    with cartesian_lock:
        try:
            future_positions = asyncio.run_coroutine_threadsafe(
                read_cartesian_motor_positions(),
                motor_loop,
            )
            motor_positions = future_positions.result()
            current_joint_degrees = joint_angles_from_motor_positions(motor_positions)
            current_joint_radians = tuple(
                math.radians(angle) for angle in current_joint_degrees
            )
            current_xyz = forward_kinematics(current_joint_radians)
            target_xyz = list(current_xyz)
            target_xyz[axis_indices[axis]] += direction * step_mm
            log_event(
                "calculations",
                "HIGH",
                f"Current tool XYZ={tuple(round(value, 2) for value in current_xyz)} mm; "
                f"target XYZ={tuple(round(value, 2) for value in target_xyz)} mm",
            )
            _, target_motor_positions, _ = calculate_cartesian_target(
                current_joint_radians,
                target_xyz,
            )
            future_move = asyncio.run_coroutine_threadsafe(
                move_cartesian_joints(target_motor_positions),
                motor_loop,
            )
            future_move.result()
            log_event(
                "motor",
                "MEDIUM",
                f"Cartesian move completed: {axis.upper()} {direction * step_mm} mm",
            )
            return f"Moved tool {axis.upper()} by {direction * step_mm} mm", 200
        except ValueError as error:
            log_event(
                "calculations",
                "LOW",
                f"Cartesian target rejected: {error}",
                severity=logging.WARNING,
            )
            return str(error), 422
        except Exception as error:
            log_event(
                "motor",
                "LOW",
                f"Cartesian move failed on {axis.upper()}: {error}",
                severity=logging.ERROR,
            )
            return f"Error moving tool along {axis.upper()}: {error}", 500

async def move_joint_axes(motor5_delta, motor6_delta, speed):
    pos_mot5, pos_mot6 = await asyncio.gather(
        motor5.get_current_position_user(),
        motor6.get_current_position_user(),
    )
    await asyncio.gather(
        motor5.move_to_position_abs_user(
            pos_mot5 + motor5_delta,
            speed_user=100000.0 * speed / 100.0,
            wait=True,
        ),
        motor6.move_to_position_abs_user(
            pos_mot6 + motor6_delta,
            speed_user=100000.0 * speed / 100.0,
            wait=True,
        ),
    )

def run_joint_move(angle_name, motor5_delta, motor6_delta, speed):
    if motor5 is None or motor6 is None or motor_loop is None:
        log_event(
            "motor",
            "LOW",
            f"Cannot move {angle_name}: motors 5/6 are not initialized",
            severity=logging.ERROR,
        )
        return "Motors 5 and 6 not initialized", 500
    log_event(
        "motor",
        "MEDIUM",
        f"Moving {angle_name} at {speed}% speed",
    )
    log_event(
        "motor",
        "HIGH",
        f"{angle_name} motor deltas=({motor5_delta}, {motor6_delta})",
    )
    try:
        future = asyncio.run_coroutine_threadsafe(
            move_joint_axes(motor5_delta, motor6_delta, speed),
            motor_loop,
        )
        future.result()
        log_event("motor", "MEDIUM", f"Completed {angle_name}")
        return f"Moved {angle_name}", 200
    except Exception as e:
        log_event(
            "motor",
            "LOW",
            f"Failed to move {angle_name}: {e}",
            severity=logging.ERROR,
        )
        return f"Error: {e}", 500

def move_servo_by(degrees):
    global current_servo_angle
    with servo_lock:
        target_angle = max(0, min(180, current_servo_angle + degrees))
        distance = abs(target_angle - current_servo_angle)
        if distance == 0:
            return

        speed = speed_percent["motor7"]
        direction = 1 if target_angle > current_servo_angle else -1
        duration = 0.5 * distance / INCREMENT_DEFAULTS["motor7"] * (100 / speed)
        interval = duration / distance
        try:
            for _ in range(distance):
                current_servo_angle += direction
                servo_kit.servo[SERVO_CHANNEL].angle = current_servo_angle
                log_event(
                    "motor",
                    "HIGH",
                    f"Gripper servo angle: {current_servo_angle} degrees",
                )
                time.sleep(interval)
        except Exception as error:
            log_event(
                "motor",
                "LOW",
                f"Gripper servo move failed: {error}",
                severity=logging.ERROR,
            )
            raise
        finally:
            log_event(
                "motor",
                "MEDIUM",
                f"Gripper servo move finished at {current_servo_angle} degrees",
            )

# --- MOTOR 1 ROUTES ---
@app.route('/forward')
def forward():
    if motor1 is None or motor_loop is None: return "Motor not initialized", 500
    log_event("motor", "MEDIUM", "Moving motor 1 forward")
    try:
        future_pos = asyncio.run_coroutine_threadsafe(motor1.get_current_position_user(), motor_loop)
        pos_mot1 = future_pos.result()
        log_event("motor", "HIGH", f"Motor 1 current position: {pos_mot1}")
        future_move = asyncio.run_coroutine_threadsafe(
            motor1.move_to_position_abs_user(pos_mot1 + increments["motor1"], speed_user=100000.0 * speed_percent["motor1"] / 100.0, wait=True), motor_loop
        )
        future_move.result()
        log_event("motor", "MEDIUM", "Motor 1 forward move completed")
        return "Forward", 200
    except Exception as e:
        log_event("motor", "LOW", f"Motor 1 forward move failed: {e}", severity=logging.ERROR)
        return f"Error: {e}", 500

@app.route('/backward')
def backward():
    if motor1 is None or motor_loop is None: return "Motor not initialized", 500
    log_event("motor", "MEDIUM", "Moving motor 1 backward")
    try:
        future_pos = asyncio.run_coroutine_threadsafe(motor1.get_current_position_user(), motor_loop)
        pos_mot1 = future_pos.result()
        log_event("motor", "HIGH", f"Motor 1 current position: {pos_mot1}")
        future_move = asyncio.run_coroutine_threadsafe(
            motor1.move_to_position_abs_user(pos_mot1 - increments["motor1"], speed_user=100000.0 * speed_percent["motor1"] / 100.0, wait=True), motor_loop
        )
        future_move.result()
        log_event("motor", "MEDIUM", "Motor 1 backward move completed")
        return "Backward", 200
    except Exception as e:
        log_event("motor", "LOW", f"Motor 1 backward move failed: {e}", severity=logging.ERROR)
        return f"Error: {e}", 500

# --- MOTOR 2 ROUTES ---
@app.route('/upward')
def upward():
    if motor2 is None or motor_loop is None: return "Motor not initialized", 500
    log_event("motor", "MEDIUM", "Moving motor 2 upward")
    try:
        future_pos = asyncio.run_coroutine_threadsafe(motor2.get_current_position_user(), motor_loop)
        pos_mot2 = future_pos.result()
        log_event("motor", "HIGH", f"Motor 2 current position: {pos_mot2}")
        future_move = asyncio.run_coroutine_threadsafe(
            motor2.move_to_position_abs_user(pos_mot2 - increments["motor2"], speed_user=100000.0 * speed_percent["motor2"] / 100.0, wait=True), motor_loop
        )
        future_move.result()
        log_event("motor", "MEDIUM", "Motor 2 upward move completed")
        return "upward", 200
    except Exception as e:
        log_event("motor", "LOW", f"Motor 2 upward move failed: {e}", severity=logging.ERROR)
        return f"Error: {e}", 500

@app.route('/downward')
def downward():
    if motor2 is None or motor_loop is None: return "Motor not initialized", 500
    log_event("motor", "MEDIUM", "Moving motor 2 downward")
    try:
        future_pos = asyncio.run_coroutine_threadsafe(motor2.get_current_position_user(), motor_loop)
        pos_mot2 = future_pos.result()
        log_event("motor", "HIGH", f"Motor 2 current position: {pos_mot2}")
        future_move = asyncio.run_coroutine_threadsafe(
            motor2.move_to_position_abs_user(pos_mot2 + increments["motor2"], speed_user=100000.0 * speed_percent["motor2"] / 100.0, wait=True), motor_loop
        )
        future_move.result()
        log_event("motor", "MEDIUM", "Motor 2 downward move completed")
        return "downward", 200
    except Exception as e:
        log_event("motor", "LOW", f"Motor 2 downward move failed: {e}", severity=logging.ERROR)
        return f"Error: {e}", 500

# --- MOTOR 3 ROUTES ---
@app.route('/upward2')
def upward2():
    if motor3 is None or motor_loop is None: return "Motor not initialized", 500
    log_event("motor", "MEDIUM", "Moving motor 3 upward")
    try:
        future_pos = asyncio.run_coroutine_threadsafe(motor3.get_current_position_user(), motor_loop)
        pos_mot3 = future_pos.result()
        log_event("motor", "HIGH", f"Motor 3 current position: {pos_mot3}")
        future_move = asyncio.run_coroutine_threadsafe(
            motor3.move_to_position_abs_user(pos_mot3 - increments["motor3"], speed_user=100000.0 * speed_percent["motor3"] / 100.0, wait=True), motor_loop
        )
        future_move.result()
        log_event("motor", "MEDIUM", "Motor 3 upward move completed")
        return "upward2", 200
    except Exception as e:
        log_event("motor", "LOW", f"Motor 3 upward move failed: {e}", severity=logging.ERROR)
        return f"Error: {e}", 500

@app.route('/downward2')
def downward2():
    if motor3 is None or motor_loop is None: return "Motor not initialized", 500
    log_event("motor", "MEDIUM", "Moving motor 3 downward")
    try:
        future_pos = asyncio.run_coroutine_threadsafe(motor3.get_current_position_user(), motor_loop)
        pos_mot3 = future_pos.result()
        log_event("motor", "HIGH", f"Motor 3 current position: {pos_mot3}")
        future_move = asyncio.run_coroutine_threadsafe(
            motor3.move_to_position_abs_user(pos_mot3 + increments["motor3"], speed_user=100000.0 * speed_percent["motor3"] / 100.0, wait=True), motor_loop
        )
        future_move.result()
        log_event("motor", "MEDIUM", "Motor 3 downward move completed")
        return "downward2", 200
    except Exception as e:
        log_event("motor", "LOW", f"Motor 3 downward move failed: {e}", severity=logging.ERROR)
        return f"Error: {e}", 500

# --- MOTOR 4 ROUTES ---
@app.route('/rot_clockwise')
def rot_clockwise():
    if motor4 is None or motor_loop is None: return "Motor not initialized", 500
    log_event("motor", "MEDIUM", "Rotating motor 4 clockwise")
    try:
        future_pos = asyncio.run_coroutine_threadsafe(motor4.get_current_position_user(), motor_loop)
        pos_mot4 = future_pos.result()
        log_event("motor", "HIGH", f"Motor 4 current position: {pos_mot4}")
        future_move = asyncio.run_coroutine_threadsafe(
            motor4.move_to_position_abs_user(pos_mot4 + increments["motor4"], speed_user=100000.0 * speed_percent["motor4"] / 100.0, wait=True), motor_loop
        )
        future_move.result()
        log_event("motor", "MEDIUM", "Motor 4 clockwise move completed")
        return "rot_clockwise", 200
    except Exception as e:
        log_event("motor", "LOW", f"Motor 4 clockwise move failed: {e}", severity=logging.ERROR)
        return f"Error: {e}", 500

@app.route('/rot_counter_clockwise')
def rot_counter_clockwise():
    if motor4 is None or motor_loop is None: return "Motor not initialized", 500
    log_event("motor", "MEDIUM", "Rotating motor 4 counter-clockwise")
    try:
        future_pos = asyncio.run_coroutine_threadsafe(motor4.get_current_position_user(), motor_loop)
        pos_mot4 = future_pos.result()
        log_event("motor", "HIGH", f"Motor 4 current position: {pos_mot4}")
        future_move = asyncio.run_coroutine_threadsafe(
            motor4.move_to_position_abs_user(pos_mot4 - increments["motor4"], speed_user=100000.0 * speed_percent["motor4"] / 100.0, wait=True), motor_loop
        )
        future_move.result()
        log_event("motor", "MEDIUM", "Motor 4 counter-clockwise move completed")
        return "rot_counter_clockwise", 200
    except Exception as e:
        log_event("motor", "LOW", f"Motor 4 counter-clockwise move failed: {e}", severity=logging.ERROR)
        return f"Error: {e}", 500

# --- ANGLE 5 ROUTES (MOTORS 5 AND 6 IN OPPOSITE DIRECTIONS) ---
@app.route('/rot_clockwise2')
def angle5_clockwise():
    step = increments["motor5"]
    return run_joint_move("Angle 5 clockwise", step, -step, speed_percent["motor5"])

@app.route('/rot_counter_clockwise2')
def angle5_counter_clockwise():
    step = -increments["motor5"]
    return run_joint_move("Angle 5 counter-clockwise", step, -step, speed_percent["motor5"])

# --- ANGLE 6 ROUTES (MOTORS 5 AND 6 IN THE SAME DIRECTION) ---
@app.route('/rot_clockwise3')
def angle6_clockwise():
    step = increments["motor6"]
    return run_joint_move("Angle 6 clockwise", step, step, speed_percent["motor6"])

@app.route('/rot_counter_clockwise3')
def angle6_counter_clockwise():
    step = -increments["motor6"]
    return run_joint_move("Angle 6 counter-clockwise", step, step, speed_percent["motor6"])

# --- MOTOR 7 ROUTES ---

@app.route('/open')
def open_servo():
    log_event("motor", "MEDIUM", "Opening gripper")
    move_servo_by(increments["motor7"])
    return f"Opened to {current_servo_angle}", 200

@app.route('/close')
def close_servo():
    log_event("motor", "MEDIUM", "Closing gripper")
    move_servo_by(-increments["motor7"])
    return f"Closed to {current_servo_angle}", 200

@app.route('/stop')
def stop():
    log_event(
        "server",
        "LOW",
        "Emergency-stop route received (this route currently does not issue motor stop commands)",
        severity=logging.WARNING,
    )
    return "Stopped", 200

if __name__ == '__main__':
    # Initialize PCA9685 servo configuration
    log_event("motor", "LOW", "Initializing PCA9685 gripper servo")
    init_pca9685_servo()
    t = threading.Thread(target=start_asyncio_loop, daemon=True)
    t.start()
    time.sleep(1)
    log_event("server", "LOW", "Starting Flask web server on 0.0.0.0:5000")
    app.run(host='0.0.0.0', port=5000, debug=True, use_reloader=False)