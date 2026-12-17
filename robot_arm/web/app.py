"""Flask app factory with injectable simulated or hardware runtimes."""

import hmac
import logging
import os
import secrets

from flask import Flask, jsonify, render_template, request, session

from ..config import RobotConfig
from ..kinematics import DH_PARAMETERS, forward_kinematics_points
from ..runtime import create_simulated_runtime
from .api import api


_LOGGER = logging.getLogger(__name__)


def create_app(runtime=None, config=None):
    if runtime is None:
        config = config or RobotConfig.from_env()
        if config.mode != "simulation":
            raise RuntimeError(
                "Hardware mode must be assembled by run.py; Flask import never "
                "initializes physical devices"
            )
        runtime = create_simulated_runtime(config)
    config = runtime.config

    auth_user = os.getenv("ROBOT_AUTH_USER")
    auth_password = os.getenv("ROBOT_AUTH_PASSWORD")
    if config.mode == "hardware" and config.web_host not in (
        "127.0.0.1",
        "localhost",
    ):
        runtime.close()
        raise RuntimeError(
            "Hardware mode must bind to loopback; use a local TLS reverse proxy "
            "for remote access"
        )
    if config.mode == "hardware" and not (auth_user and auth_password):
        runtime.close()
        raise RuntimeError(
            "Hardware mode requires ROBOT_AUTH_USER and ROBOT_AUTH_PASSWORD"
        )

    app = Flask(__name__, template_folder="templates", static_folder="static")
    app.secret_key = os.getenv("ROBOT_SECRET_KEY") or secrets.token_urlsafe(32)
    app.config.update(
        SESSION_COOKIE_HTTPONLY=True,
        SESSION_COOKIE_SAMESITE="Strict",
        SESSION_COOKIE_SECURE=config.mode == "hardware",
        MAX_CONTENT_LENGTH=16 * 1024,
    )
    app.extensions["robot_runtime"] = runtime
    app.register_blueprint(api)

    @app.before_request
    def authenticate_request():
        if not (auth_user and auth_password):
            return None
        authorization = request.authorization
        if (
            authorization is None
            or not hmac.compare_digest(authorization.username or "", auth_user)
            or not hmac.compare_digest(
                authorization.password or "", auth_password
            )
        ):
            return (
                jsonify(error="Authentication required"),
                401,
                {"WWW-Authenticate": 'Basic realm="Robot control"'},
            )
        return None

    @app.after_request
    def add_security_headers(response):
        response.headers.setdefault("X-Content-Type-Options", "nosniff")
        response.headers.setdefault("X-Frame-Options", "DENY")
        response.headers.setdefault("Referrer-Policy", "no-referrer")
        response.headers.setdefault(
            "Content-Security-Policy",
            "default-src 'self'; script-src 'self' 'unsafe-inline'; "
            "style-src 'self' 'unsafe-inline'; img-src 'self' data:; "
            "connect-src 'self'; frame-ancestors 'none'",
        )
        return response

    @app.context_processor
    def inject_template_state():
        token = session.get("csrf_token")
        if token is None:
            token = secrets.token_urlsafe(32)
            session["csrf_token"] = token
        return {"csrf_token": token}

    @app.get("/")
    def index():
        try:
            state = runtime.submit(runtime.motion.status(), timeout=5)
        except Exception as error:
            _LOGGER.exception("Unable to read application status")
            return render_template(
                "error.html",
                error=f"Unable to read application status: {error}",
            ), 503
        return render_template(
            "index.html",
            **runtime.settings.snapshot(),
            calibration=state["calibration"],
            homing_joints=runtime.motion.homing_joints,
            robot_mode=config.mode,
            camera_available=runtime.camera_follower is not None,
            camera2_available=runtime.camera2_follower is not None,
            camera_fixed_y_mm=config.camera_fixed_y_mm,
            camera_arm_target_z=config.camera_arm_target_z,
            software_stop_latched=state["software_stop_latched"],
            max_joint_change_degrees=config.max_joint_change_degrees,
            joint_gear_ratios=config.joint_gear_ratios,
            robot_page_config={
                "referencePoints": forward_kinematics_points((0.0,) * 6),
                "dhParameters": DH_PARAMETERS,
            },
        )

    return app
