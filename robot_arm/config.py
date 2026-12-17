"""Validated, hardware-independent configuration for the robot application."""

from dataclasses import dataclass
import math
import os
from pathlib import Path

from .kinematics import DH_PARAMETERS


CAMERA_MODEL_LENGTH_TO_MM = 10.0


def camera_model_length_to_mm(value):
    return float(value) * CAMERA_MODEL_LENGTH_TO_MM


def _env_bool(name, default):
    value = os.getenv(name)
    if value is None:
        return default
    value = value.strip().lower()
    if value in ("1", "true", "yes", "on"):
        return True
    if value in ("0", "false", "no", "off"):
        return False
    raise ValueError(f"{name} must be true or false")


@dataclass(frozen=True)
class HomeScanSettings:
    """Joint-space tuning shared by every KY-003 home scan."""

    coarse_step_degrees: float = 10.0
    speed_degrees_per_second: float = 10.0
    backoff_degrees: float = 2.0
    fine_step_degrees: float = 0.5
    max_seek_degrees: float = 180.0
    max_edge_search_degrees: float = 45.0
    poll_interval_seconds: float = 0.01
    debounce_samples: int = 3

    def __post_init__(self):
        for name in (
            "coarse_step_degrees",
            "speed_degrees_per_second",
            "backoff_degrees",
            "fine_step_degrees",
            "max_seek_degrees",
            "max_edge_search_degrees",
            "poll_interval_seconds",
        ):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be positive and finite")
        if type(self.debounce_samples) is not int or self.debounce_samples < 1:
            raise ValueError("HOME_SENSOR_DEBOUNCE_SAMPLES must be a positive integer")

    @classmethod
    def from_env(cls):
        try:
            return cls(
                coarse_step_degrees=float(os.getenv("HOME_COARSE_STEP_DEGREES", "10")),
                speed_degrees_per_second=float(
                    os.getenv("HOME_SCAN_SPEED_DEG_PER_SEC", "10")
                ),
                backoff_degrees=float(os.getenv("HOME_BACKOFF_DEGREES", "2")),
                fine_step_degrees=float(os.getenv("HOME_FINE_STEP_DEGREES", "0.5")),
                max_seek_degrees=float(os.getenv("HOME_MAX_SEEK_DEGREES", "180")),
                max_edge_search_degrees=float(
                    os.getenv("HOME_MAX_EDGE_SEARCH_DEGREES", "45")
                ),
                poll_interval_seconds=float(
                    os.getenv("HOME_SENSOR_POLL_SECONDS", "0.01")
                ),
                debounce_samples=int(os.getenv("HOME_SENSOR_DEBOUNCE_SAMPLES", "3")),
            )
        except ValueError as error:
            raise ValueError("Invalid HOME_* environment setting") from error


def _env_per_joint(name, default, parse, missing):
    """Parse a comma-separated list of up to six per-joint values."""
    raw = os.getenv(name)
    if raw is None:
        return default
    entries = [entry.strip().lower() for entry in raw.split(",")]
    if len(entries) > 6:
        raise ValueError(f"{name} accepts at most six comma-separated values")
    values = [
        missing if entry in ("", "-", "none") else parse(entry)
        for entry in entries
    ]
    return tuple(values + [missing] * (6 - len(values)))


@dataclass(frozen=True)
class RobotConfig:
    dh_parameters: tuple = DH_PARAMETERS
    joint_gear_ratios: tuple[float, ...] = (13.5, 150.0, 150.0, 48.0, 67.82 * 39.95/90, 67.82* 39.95/90)
    motor_direction_signs: tuple[int, ...] = (1, 1, 1, -1, 1, 1)
    max_joint_change_degrees: float = 200.0
    cartesian_joint_speed_degrees_per_second: float = 2.0
    cartesian_wrist_joint_speed_degrees_per_second: float = 5.0
    motor_increment_defaults: tuple[int, ...] = (
        200,
        500,
        400,
        200,
        250,
        250,
        50,
    )
    motor_speed_defaults: tuple[int, ...] = (100, 100, 100, 100, 100, 100, 100)
    cartesian_increment_default_mm: int = 10
    cartesian_increment_min_mm: int = 1
    cartesian_increment_max_mm: int = 200
    can_channel: str = "can0"
    can_bitrate: int = 500_000
    servo_channel: int = 0
    camera_device: str = "/dev/video3"
    camera_servo_channel: int = 14
    camera_servo_direction: int = -1
    camera_tilt_servo_channel: int = 15
    camera_tilt_servo_direction: int = 1
    camera_servo_clockwise_angle_sign: int = 1
    camera2_device: str = "/dev/video1"
    camera2_servo_channel: int = 12
    camera2_servo_direction: int =  1
    camera2_tilt_servo_channel: int = 13
    camera2_tilt_servo_direction: int = -1
    # One active-low KY-003 per joint (not per motor); None = not installed.
    home_sensor_gpio_pins: tuple[int | None, ...] = (17, None, None, None, None, None)
    home_scan_directions: tuple[int, ...] = (1, 1, 1, 1, 1, 1)
    home_scan: HomeScanSettings = HomeScanSettings()
    camera_enabled: bool = True
    camera2_enabled: bool = True
    camera_fixed_y: float = -25.0
    camera_arm_target_z: float = 240.0
    calibration_path: Path = Path("data/calibration.json")
    saved_motor_positions_path: Path = Path("data/saved_motor_positions.json")
    mode: str = "hardware"
    web_host: str = "127.0.0.1"
    web_port: int = 5000

    @property
    def camera_fixed_y_mm(self):
        return camera_model_length_to_mm(self.camera_fixed_y)

    def __post_init__(self):
        if len(self.joint_gear_ratios) != 6 or any(
            isinstance(ratio, bool) or not math.isfinite(ratio) or ratio <= 0
            for ratio in self.joint_gear_ratios
        ):
            raise ValueError("Exactly six positive, finite gear ratios are required")
        if len(self.motor_direction_signs) != 6 or any(
            type(sign) is not int or sign not in (-1, 1)
            for sign in self.motor_direction_signs
        ):
            raise ValueError("Exactly six motor direction signs of -1 or 1 are required")
        if len(self.motor_increment_defaults) != 7 or any(
            type(value) is not int for value in self.motor_increment_defaults
        ):
            raise ValueError("Exactly seven whole-number motor increments are required")
        if len(self.motor_speed_defaults) != 7 or any(
            not 10 <= speed <= 100 for speed in self.motor_speed_defaults
        ):
            raise ValueError("Exactly seven motor speeds from 10 to 100 are required")
        if not math.isfinite(self.max_joint_change_degrees) or self.max_joint_change_degrees <= 0:
            raise ValueError("The maximum joint change must be positive and finite")
        if not math.isfinite(self.cartesian_joint_speed_degrees_per_second) or self.cartesian_joint_speed_degrees_per_second <= 0:
            raise ValueError("The Cartesian joint speed must be positive and finite")
        if not math.isfinite(self.cartesian_wrist_joint_speed_degrees_per_second) or self.cartesian_wrist_joint_speed_degrees_per_second <= 0:
            raise ValueError("The Cartesian wrist joint speed must be positive and finite")
        if not (
            1 <= self.cartesian_increment_min_mm
            <= self.cartesian_increment_default_mm
            <= self.cartesian_increment_max_mm
        ):
            raise ValueError("Cartesian increment limits and default are inconsistent")
        if len(self.home_sensor_gpio_pins) != 6 or any(
            pin is not None and (type(pin) is not int or not 0 <= pin <= 27)
            for pin in self.home_sensor_gpio_pins
        ):
            raise ValueError(
                "HOME_SENSOR_GPIO_PINS needs six BCM pins from 0 to 27 or none"
            )
        installed_pins = [pin for pin in self.home_sensor_gpio_pins if pin is not None]
        if len(set(installed_pins)) != len(installed_pins):
            raise ValueError("Each joint needs its own home sensor GPIO pin")
        if len(self.home_scan_directions) != 6 or any(
            type(direction) is not int or direction not in (-1, 1)
            for direction in self.home_scan_directions
        ):
            raise ValueError("HOME_SCAN_DIRECTIONS needs six values of 1 or -1")
        if self.mode not in ("simulation", "hardware"):
            raise ValueError("ROBOT_MODE must be 'simulation' or 'hardware'")
        if self.mode == "hardware" and self.web_host not in (
            "127.0.0.1",
            "localhost",
        ):
            raise ValueError(
                "Hardware mode must bind to loopback; use a local TLS reverse proxy "
                "for remote access"
            )
        if not 1 <= self.web_port <= 65535:
            raise ValueError("WEB_PORT must be between 1 and 65535")
        if self.can_bitrate <= 0:
            raise ValueError("CAN_BITRATE must be positive")
        if not 0 <= self.servo_channel <= 15:
            raise ValueError("SERVO_CHANNEL must be between 0 and 15")
        if not isinstance(self.camera_device, str) or not self.camera_device.strip():
            raise ValueError("CAMERA_DEVICE must be a non-empty device path")
        if not isinstance(self.camera2_device, str) or not self.camera2_device.strip():
            raise ValueError("CAMERA2_DEVICE must be a non-empty device path")
        if self.mode == "hardware" and self.camera_enabled and self.camera2_enabled and os.path.realpath(self.camera_device) == os.path.realpath(self.camera2_device):
            raise ValueError("CAMERA_DEVICE and CAMERA2_DEVICE must refer to different devices")
        if not 0 <= self.camera_servo_channel <= 15:
            raise ValueError("CAMERA_SERVO_CHANNEL must be between 0 and 15")
        if not 0 <= self.camera_tilt_servo_channel <= 15:
            raise ValueError("CAMERA_TILT_SERVO_CHANNEL must be between 0 and 15")
        if not 0 <= self.camera2_servo_channel <= 15:
            raise ValueError("CAMERA2_SERVO_CHANNEL must be between 0 and 15")
        if not 0 <= self.camera2_tilt_servo_channel <= 15:
            raise ValueError("CAMERA2_TILT_SERVO_CHANNEL must be between 0 and 15")
        if self.mode == "hardware" and len({
            self.servo_channel, self.camera_servo_channel,
            self.camera_tilt_servo_channel, self.camera2_servo_channel,
            self.camera2_tilt_servo_channel,
        }) != 5:
            raise ValueError(
                "The camera servos and gripper need separate PCA9685 channels"
            )
        if self.camera_servo_direction not in (-1, 1):
            raise ValueError("CAMERA_SERVO_DIRECTION must be 1 or -1")
        if self.camera_tilt_servo_direction not in (-1, 1):
            raise ValueError("CAMERA_TILT_SERVO_DIRECTION must be 1 or -1")
        if self.camera2_servo_direction not in (-1, 1):
            raise ValueError("CAMERA2_SERVO_DIRECTION must be 1 or -1")
        if self.camera2_tilt_servo_direction not in (-1, 1):
            raise ValueError("CAMERA2_TILT_SERVO_DIRECTION must be 1 or -1")
        if self.camera_servo_clockwise_angle_sign not in (-1, 1):
            raise ValueError("CAMERA_SERVO_CLOCKWISE_ANGLE_SIGN must be 1 or -1")
        if not math.isfinite(self.camera_fixed_y):
            raise ValueError("CAMERA_FIXED_Y must be finite")
        if not math.isfinite(self.camera_arm_target_z):
            raise ValueError("CAMERA_ARM_TARGET_Z must be finite")
        if not self.can_channel:
            raise ValueError("CAN_CHANNEL must not be empty")

    def validate_hardware_deployment(self):
        if self.mode != "hardware":
            raise ValueError("Hardware deployment requires ROBOT_MODE=hardware")
        if not (
            os.getenv("ROBOT_AUTH_USER") and os.getenv("ROBOT_AUTH_PASSWORD")
        ):
            raise RuntimeError(
                "Hardware mode requires ROBOT_AUTH_USER and ROBOT_AUTH_PASSWORD"
            )

    @classmethod
    def from_env(cls):
        """Read deployment-only settings; simulation is the safe default."""
        mode = os.getenv("ROBOT_MODE", "simulation").lower()
        try:
            port = int(os.getenv("WEB_PORT", "5000"))
            bitrate = int(os.getenv("CAN_BITRATE", "500000"))
            servo_channel = int(os.getenv("SERVO_CHANNEL", str(cls.servo_channel)))
            camera_servo_channel = int(os.getenv("CAMERA_SERVO_CHANNEL", "14"))
            camera2_servo_channel = int(os.getenv("CAMERA2_SERVO_CHANNEL", str(cls.camera2_servo_channel)))
            camera2_servo_direction = int(os.getenv("CAMERA2_SERVO_DIRECTION", str(cls.camera2_servo_direction)))
            camera2_tilt_servo_channel = int(os.getenv("CAMERA2_TILT_SERVO_CHANNEL", str(cls.camera2_tilt_servo_channel)))
            camera2_tilt_servo_direction = int(os.getenv("CAMERA2_TILT_SERVO_DIRECTION", str(cls.camera2_tilt_servo_direction)))
            camera_tilt_servo_channel = int(
                os.getenv("CAMERA_TILT_SERVO_CHANNEL", str(cls.camera_tilt_servo_channel))
            )
            camera_servo_direction = int(
                os.getenv("CAMERA_SERVO_DIRECTION", str(cls.camera_servo_direction))
            )
            camera_tilt_servo_direction = int(
                os.getenv("CAMERA_TILT_SERVO_DIRECTION", str(cls.camera_tilt_servo_direction))
            )
            camera_servo_clockwise_angle_sign = int(
                os.getenv("CAMERA_SERVO_CLOCKWISE_ANGLE_SIGN", "1")
            )
            camera_fixed_y = float(os.getenv("CAMERA_FIXED_Y", "-15"))
            camera_arm_target_z = float(os.getenv("CAMERA_ARM_TARGET_Z", "240"))
        except ValueError as error:
            raise ValueError(
                "WEB_PORT, CAN_BITRATE, SERVO_CHANNEL, CAMERA_SERVO_CHANNEL, "
                "CAMERA_TILT_SERVO_CHANNEL, CAMERA2_SERVO_CHANNEL, CAMERA_SERVO_DIRECTION, "
                "CAMERA2_SERVO_DIRECTION, CAMERA2_TILT_SERVO_CHANNEL, "
                "CAMERA2_TILT_SERVO_DIRECTION, "
                "CAMERA_TILT_SERVO_DIRECTION, and CAMERA_SERVO_CLOCKWISE_ANGLE_SIGN "
                "must be integers; CAMERA_FIXED_Y and CAMERA_ARM_TARGET_Z "
                "must be numeric"
            ) from error

        try:
            home_sensor_gpio_pins = _env_per_joint(
                "HOME_SENSOR_GPIO_PINS", cls.home_sensor_gpio_pins, int, None
            )
            home_scan_directions = _env_per_joint(
                "HOME_SCAN_DIRECTIONS", cls.home_scan_directions, int, 1
            )
        except ValueError as error:
            raise ValueError(
                "HOME_SENSOR_GPIO_PINS and HOME_SCAN_DIRECTIONS must be "
                f"comma-separated integers: {error}"
            ) from error

        return cls(
            home_sensor_gpio_pins=home_sensor_gpio_pins,
            home_scan_directions=home_scan_directions,
            home_scan=HomeScanSettings.from_env(),
            mode=mode,
            web_host=os.getenv("WEB_HOST", "127.0.0.1"),
            web_port=port,
            can_channel=os.getenv("CAN_CHANNEL", "can0"),
            can_bitrate=bitrate,
            servo_channel=servo_channel,
            camera_device=os.getenv("CAMERA_DEVICE", cls.camera_device),
            camera2_device=os.getenv("CAMERA2_DEVICE", cls.camera2_device),
            camera2_servo_channel=camera2_servo_channel,
            camera2_servo_direction=camera2_servo_direction,
            camera2_tilt_servo_channel=camera2_tilt_servo_channel,
            camera2_tilt_servo_direction=camera2_tilt_servo_direction,
            camera_servo_channel=camera_servo_channel,
            camera_servo_direction=camera_servo_direction,
            camera_tilt_servo_channel=camera_tilt_servo_channel,
            camera_tilt_servo_direction=camera_tilt_servo_direction,
            camera_servo_clockwise_angle_sign=camera_servo_clockwise_angle_sign,
            camera_enabled=_env_bool("CAMERA_ENABLED", True),
            camera2_enabled=_env_bool("CAMERA2_ENABLED", True),
            camera_fixed_y=camera_fixed_y,
            camera_arm_target_z=camera_arm_target_z,
            calibration_path=Path(
                os.getenv(
                    "ROBOT_CALIBRATION_PATH",
                    "data/calibration.json"
                    if mode == "hardware"
                    else "data/simulation-calibration.json",
                )
            ),
            saved_motor_positions_path=Path(
                os.getenv(
                    "ROBOT_SAVED_MOTOR_POSITIONS_PATH",
                    "data/saved_motor_positions.json",
                )
            ),
        )
