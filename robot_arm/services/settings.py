"""Thread-safe user-adjustable motion settings."""

import threading


_INCREMENT_LIMITS = (
    (10, 200, 10),
    (10, 500, 10),
    (10, 400, 10),
    (10, 200, 10),
    (10, 250, 10),
    (10, 250, 10),
    (5, 50, 5),
)


class ControlSettings:
    def __init__(self, config):
        self._lock = threading.RLock()
        self._speeds = {
            f"motor{index}": value
            for index, value in enumerate(config.motor_speed_defaults, start=1)
        }
        self._increments = {
            f"motor{index}": value
            for index, value in enumerate(config.motor_increment_defaults, start=1)
        }
        self._cartesian_steps = {
            axis: config.cartesian_increment_default_mm for axis in ("x", "y", "z")
        }
        self.config = config

    def snapshot(self):
        with self._lock:
            return {
                "speed_percent": dict(self._speeds),
                "increments": dict(self._increments),
                "cartesian_increments_mm": dict(self._cartesian_steps),
                "cartesian_step_min_mm": self.config.cartesian_increment_min_mm,
                "cartesian_step_max_mm": self.config.cartesian_increment_max_mm,
            }

    def motor_speed(self, motor_number):
        with self._lock:
            return self._speeds[f"motor{motor_number}"]

    def motor_increment(self, motor_number):
        with self._lock:
            return self._increments[f"motor{motor_number}"]

    def set_motor_speed(self, motor_number, value):
        if (
            type(motor_number) is not int
            or type(value) is not int
            or motor_number not in range(1, 8)
            or value not in range(10, 101)
        ):
            raise ValueError("Motor speed must be from 10 to 100 percent")
        with self._lock:
            self._speeds[f"motor{motor_number}"] = value

    def set_motor_increment(self, motor_number, value):
        if type(motor_number) is not int or motor_number not in range(1, 8):
            raise ValueError("Invalid motor ID")
        if type(value) is not int:
            raise ValueError("Motor increment must be a whole number")
        minimum, maximum, step = _INCREMENT_LIMITS[motor_number - 1]
        if value < minimum or value > maximum or value % step:
            raise ValueError(
                f"Motor {motor_number} increment must be from {minimum} to "
                f"{maximum} in steps of {step}"
            )
        with self._lock:
            self._increments[f"motor{motor_number}"] = value

    def cartesian_step(self, axis):
        with self._lock:
            return self._cartesian_steps[axis]

    def set_cartesian_step(self, axis, value):
        if axis not in self._cartesian_steps:
            raise ValueError("Invalid Cartesian axis")
        if type(value) is not int:
            raise ValueError("Cartesian increment must be a whole number")
        if not (
            self.config.cartesian_increment_min_mm
            <= value
            <= self.config.cartesian_increment_max_mm
        ):
            raise ValueError("Cartesian increment must be from 1 to 200 mm")
        with self._lock:
            self._cartesian_steps[axis] = value
