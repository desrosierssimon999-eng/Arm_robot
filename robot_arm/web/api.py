"""REST endpoints. Physical commands use POST and require a session CSRF token."""

import hmac
import logging
import math
import re

from flask import (
    Blueprint,
    Response,
    current_app,
    jsonify,
    request,
    session,
    stream_with_context,
)

from ..kinematics import JointMotionLimitError, UnreachableTargetError
from ..services.homing import HomingError
from ..services.motion import (
    RobotNotReadyError,
    SoftwareStopError,
    SoftwareStopLatchedError,
)


api = Blueprint("robot_api", __name__)
_LOGGER = logging.getLogger(__name__)


def _runtime():
    return current_app.extensions["robot_runtime"]


def _json_body():
    body = request.get_json(silent=True)
    if body is None:
        return {}
    if not isinstance(body, dict):
        raise ValueError("Request body must be a JSON object")
    return body


def _xyz_vector(value, name):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f"{name} must be an array of three numbers")
    if any(isinstance(component, bool) for component in value):
        raise ValueError(f"{name} values must be numeric, not boolean")
    try:
        vector = tuple(float(component) for component in value)
    except (TypeError, ValueError) as error:
        raise ValueError(f"{name} values must be numeric: {error}") from error
    if not all(math.isfinite(component) for component in vector):
        raise ValueError(f"{name} values must be finite")
    return vector


def _approach_arguments():
    body = _json_body()
    if "direction" not in body:
        if "offset" in body or "roll_degrees" in body:
            raise ValueError("A tool direction is required when sending offsets or roll")
        return None, body.get("orientation", "top")
    if "orientation" in body:
        raise ValueError("Provide either a direction vector or a named orientation")
    offset = _xyz_vector(body.get("offset", [0.0, 0.0, 0.0]), "offset")
    direction = _xyz_vector(body["direction"], "direction")
    raw_roll = body.get("roll_degrees", 0.0)
    if isinstance(raw_roll, bool):
        raise ValueError("roll_degrees must be a finite number")
    try:
        roll_degrees = float(raw_roll)
    except (TypeError, ValueError) as error:
        raise ValueError(f"roll_degrees must be numeric: {error}") from error
    if not math.isfinite(roll_degrees):
        raise ValueError("roll_degrees must be a finite number")
    return (offset, direction, roll_degrees), None


def _value(name, *, query_name=None):
    body = _json_body()
    if name in body:
        return body[name]
    return request.args.get(query_name or name)


def _integer(name):
    value = _value(name)
    if isinstance(value, bool):
        raise ValueError(f"{name} must be a whole number")
    if isinstance(value, int):
        return value
    if isinstance(value, str) and re.fullmatch(r"[+-]?\d+", value.strip()):
        return int(value)
    raise ValueError(f"{name} must be a whole number")


def _execute(coroutine, *, success_status=200, timeout=180):
    try:
        result = _runtime().submit(coroutine, timeout=timeout)
        return jsonify(result), success_status
    except (UnreachableTargetError, JointMotionLimitError, HomingError) as error:
        return jsonify(error=str(error)), 422
    except (RobotNotReadyError, SoftwareStopLatchedError) as error:
        return jsonify(error=str(error)), 409
    except SoftwareStopError as error:
        _LOGGER.exception("One or more actuators failed to stop")
        return jsonify(error=str(error), failures=error.failures), 503
    except ValueError as error:
        return jsonify(error=str(error)), 400
    except TimeoutError as error:
        _LOGGER.exception("Robot command timed out")
        return jsonify(error=str(error)), 504
    except Exception:
        _LOGGER.exception("Robot command failed")
        return jsonify(error="Robot command failed; consult server logs"), 500


@api.before_app_request
def require_csrf_token():
    if request.method != "POST":
        return None
    expected = session.get("csrf_token")
    supplied = request.headers.get("X-CSRF-Token", "")
    if not expected or not hmac.compare_digest(expected, supplied):
        return jsonify(error="Missing or invalid CSRF token"), 403
    return None


@api.get("/api/v1/status")
@api.get("/status")
def status():
    return _execute(_runtime().motion.status())


@api.get("/api/v1/robot-state")
@api.get("/robot-state")
def robot_state():
    return _execute(_runtime().motion.read_robot_state())


def _camera_follower(camera_number):
    return _runtime().camera_follower if camera_number == 1 else _runtime().camera2_follower


@api.get("/api/v1/camera/status", defaults={"camera_number": 1})
@api.get("/api/v1/camera2/status", defaults={"camera_number": 2})
def camera_follower_status(camera_number):
    camera_follower = _camera_follower(camera_number)
    if camera_follower is None:
        if camera_number == 2:
            return jsonify(
                available=False, state="unavailable", following=False,
                error="Camera following is only available in hardware mode",
                servo_angle=None, tilt_servo_angle=None, bbox_center=None,
            )
        return jsonify(
            available=False,
            state="unavailable",
            following=False,
            error="Camera following is only available in hardware mode",
            fixed_y=_runtime().config.camera_fixed_y,
            fixed_y_mm=_runtime().config.camera_fixed_y_mm,
            arm_target_z=_runtime().config.camera_arm_target_z,
            servo_angle=None,
            tilt_servo_angle=None,
            camera_angle=None,
            predicted_x=None,
            predicted_x_mm=None,
            bbox_center=None,
        )
    return jsonify(camera_follower.status())


@api.post("/api/v1/camera/follow", defaults={"camera_number": 1})
@api.post("/api/v1/camera2/follow", defaults={"camera_number": 2})
def set_camera_following(camera_number):
    camera_follower = _camera_follower(camera_number)
    if camera_follower is None:
        return jsonify(error="Camera following is only available in hardware mode"), 503
    try:
        body = _json_body()
        enabled = body.get("enabled")
        if type(enabled) is not bool:
            raise ValueError("enabled must be a boolean")
        return jsonify(camera_follower.set_following(enabled))
    except ValueError as error:
        return jsonify(error=str(error)), 400
    except RuntimeError as error:
        return jsonify(error=str(error)), 409


@api.get("/api/v1/camera/stream", defaults={"camera_number": 1})
@api.get("/api/v1/camera2/stream", defaults={"camera_number": 2})
def camera_preview_stream(camera_number):
    camera_follower = _camera_follower(camera_number)
    if camera_follower is None:
        return jsonify(error="Camera preview is only available in hardware mode"), 503
    camera_status = camera_follower.status()
    if camera_status["state"] in ("stopped", "error"):
        return jsonify(error=camera_status["error"] or "Camera is not running"), 503

    def generate_frames():
        sequence = 0
        while True:
            frame, sequence = camera_follower.wait_for_preview(sequence, timeout=5)
            if frame is None:
                state = camera_follower.status()
                if state["state"] in ("stopped", "error"):
                    return
                continue
            yield (
                b"--frame\r\n"
                b"Content-Type: image/jpeg\r\n"
                + f"Content-Length: {len(frame)}\r\n\r\n".encode("ascii")
                + frame
                + b"\r\n"
            )

    return Response(
        stream_with_context(generate_frames()),
        mimetype="multipart/x-mixed-replace; boundary=frame",
        headers={"Cache-Control": "no-store, no-cache, must-revalidate"},
    )


@api.get("/api/v1/motors/positions")
@api.get("/motor-positions")
def motor_positions():
    return _execute(_runtime().motion.read_motor_positions())


@api.get("/api/v1/motors/saved-position")
@api.get("/saved-motor-position")
def saved_motor_position_status():
    return _execute(_runtime().motion.saved_motor_position_status())


@api.post("/api/v1/motors/saved-position")
@api.post("/save-motor-position")
def save_motor_position():
    return _execute(_runtime().motion.save_motor_positions())


@api.post("/api/v1/motors/saved-position/set")
@api.post("/set-saved-motor-position")
def set_saved_motor_position():
    try:
        body = _json_body()
    except ValueError as error:
        return jsonify(error=str(error)), 400
    return _execute(
        _runtime().motion.set_saved_motor_positions(
            body.get("operator_confirmed")
        )
    )


@api.post("/api/v1/calibration/zero")
@api.post("/calibrate-zero")
def capture_dh_zero():
    return _execute(_runtime().motion.capture_dh_zero())


@api.post("/api/v1/homing")
def home_joints():
    try:
        body = _json_body()
    except ValueError as error:
        return jsonify(error=str(error)), 400
    return _execute(
        _runtime().motion.home_joints(
            body.get("joints"), body.get("operator_confirmed")
        ),
        timeout=900,
    )


@api.post("/api/v1/calibration/confirm")
def confirm_saved_calibration():
    return _execute(_runtime().motion.confirm_stored_calibration())


@api.post("/api/v1/cartesian/preview")
@api.post("/cartesian-preview")
def cartesian_preview():
    try:
        body = _json_body()
        raw_offset = tuple(
            body[axis] if axis in body else request.args.get(f"d{axis}", "")
            for axis in ("x", "y", "z")
        )
        if any(isinstance(value, bool) for value in raw_offset):
            raise ValueError("Boolean XYZ offsets are not valid")
        offset = tuple(float(value) for value in raw_offset)
    except (TypeError, ValueError) as error:
        return jsonify(error=f"XYZ offsets must be numeric: {error}"), 400
    return _execute(_runtime().motion.preview_cartesian(offset))


@api.post("/api/v1/cartesian/approach/preview")
def cartesian_approach_preview():
    try:
        tool_pose, orientation = _approach_arguments()
    except ValueError as error:
        return jsonify(error=str(error)), 400
    if tool_pose is not None:
        offset, direction, roll_degrees = tool_pose
        return _execute(
            _runtime().motion.preview_tool_pose(offset, direction, roll_degrees)
        )
    return _execute(_runtime().motion.preview_approach(orientation))


@api.post("/api/v1/cartesian/approach")
def cartesian_approach():
    try:
        tool_pose, orientation = _approach_arguments()
    except ValueError as error:
        return jsonify(error=str(error)), 400
    if tool_pose is not None:
        offset, direction, roll_degrees = tool_pose
        return _execute(
            _runtime().motion.move_tool_pose(offset, direction, roll_degrees)
        )
    return _execute(_runtime().motion.move_approach(orientation))


@api.post("/api/v1/cartesian/increment")
@api.post("/cartesian-increment")
def set_cartesian_increment():
    try:
        axis = _value("axis")
        value = _integer("value")
        _runtime().settings.set_cartesian_step(axis, value)
        return jsonify(axis=axis, step_mm=value)
    except (TypeError, ValueError) as error:
        return jsonify(error=str(error)), 400


@api.post("/api/v1/cartesian/jog")
@api.post("/cartesian-jog")
def cartesian_jog():
    try:
        axis = _value("axis")
        direction = _integer("direction")
        raw_step = _value("step_mm")
        step_mm = (
            _runtime().settings.cartesian_step(axis)
            if raw_step is None
            else _integer("step_mm")
        )
    except (TypeError, ValueError, KeyError) as error:
        return jsonify(error=f"Invalid Cartesian jog parameters: {error}"), 400
    try:
        _runtime().settings.set_cartesian_step(axis, step_mm)
    except (TypeError, ValueError) as error:
        return jsonify(error=str(error)), 400
    return _execute(_runtime().motion.jog_cartesian(axis, direction, step_mm))


def _manual_command(command):
    return _execute(_runtime().motion.move_manual(command))


@api.post("/api/v1/manual/<command>")
def manual_command(command):
    return _manual_command(command)


@api.post("/api/v1/diagnostics/joints/<int:joint_number>/positive-step")
@api.post("/test/<int:joint_number>")
def test_joint_direction(joint_number):
    return _execute(_runtime().motion.test_joint_direction(joint_number))


_LEGACY_MANUAL_COMMANDS = (
    "forward",
    "backward",
    "upward",
    "downward",
    "upward2",
    "downward2",
    "rot_clockwise",
    "rot_counter_clockwise",
    "rot_clockwise2",
    "rot_counter_clockwise2",
    "rot_clockwise3",
    "rot_counter_clockwise3",
)


def _register_legacy_manual_routes():
    for command in _LEGACY_MANUAL_COMMANDS:
        api.add_url_rule(
            f"/{command}",
            endpoint=f"legacy_{command}",
            view_func=lambda command=command: _manual_command(command),
            methods=["POST"],
        )


_register_legacy_manual_routes()


@api.post("/api/v1/gripper/<action>")
def gripper_command(action):
    directions = {"open": 1, "close": -1}
    if action not in directions:
        return jsonify(error="Gripper action must be 'open' or 'close'"), 400
    try:
        body = _json_body()
        additional_degrees = body.get("additional_degrees", 0)
        if (
            isinstance(additional_degrees, bool)
            or not isinstance(additional_degrees, (int, float))
            or not math.isfinite(additional_degrees)
            or not 0 <= additional_degrees <= 10
        ):
            raise ValueError(
                "additional_degrees must be from 0 to 10 degrees"
            )
        if action != "close" and additional_degrees:
            raise ValueError("additional_degrees is only valid when closing")
    except ValueError as error:
        return jsonify(error=str(error)), 400
    return _execute(
        _runtime().motion.move_gripper(
            directions[action],
            additional_degrees,
        )
    )


for _action in ("open", "close"):
    api.add_url_rule(
        f"/{_action}",
        endpoint=f"legacy_gripper_{_action}",
        view_func=lambda action=_action: _execute(
            _runtime().motion.move_gripper(1 if action == "open" else -1)
        ),
        methods=["POST"],
    )


@api.post("/api/v1/motors/<int:motor_number>/settings")
def update_motor_settings(motor_number):
    try:
        body = _json_body()
        if "speed_percent" in body:
            value = body["speed_percent"]
            if type(value) is not int:
                raise ValueError("speed_percent must be a whole number")
            _runtime().settings.set_motor_speed(motor_number, value)
            return jsonify(motor=motor_number, speed_percent=value)
        if "increment" in body:
            value = body["increment"]
            if type(value) is not int:
                raise ValueError("increment must be a whole number")
            _runtime().settings.set_motor_increment(motor_number, value)
            return jsonify(motor=motor_number, increment=value)
        raise ValueError("Specify speed_percent or increment")
    except (TypeError, ValueError) as error:
        return jsonify(error=str(error)), 400


@api.post("/speed")
def legacy_set_motor_speed():
    try:
        motor_number = int(request.args.get("motor", ""))
        value = _integer("value")
        _runtime().settings.set_motor_speed(motor_number, value)
        return jsonify(motor=motor_number, speed_percent=value)
    except (TypeError, ValueError) as error:
        return jsonify(error=str(error)), 400


@api.post("/increment")
def legacy_set_motor_increment():
    try:
        motor_number = int(request.args.get("motor", ""))
        value = _integer("value")
        _runtime().settings.set_motor_increment(motor_number, value)
        return jsonify(motor=motor_number, increment=value)
    except (TypeError, ValueError) as error:
        return jsonify(error=str(error)), 400


@api.post("/api/v1/safety/stop")
@api.post("/stop")
def software_emergency_stop():
    return _execute(_runtime().motion.emergency_stop())


@api.post("/api/v1/safety/reset")
def reset_software_stop():
    try:
        operator_confirmed = _json_body().get("operator_confirmed")
    except ValueError as error:
        return jsonify(error=str(error)), 400
    return _execute(
        _runtime().motion.reset_software_stop(operator_confirmed)
    )
