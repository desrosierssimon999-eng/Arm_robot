"""In-memory hardware substitutes for tests and safe UI development."""

import asyncio
import time

from ..kinematics.motor_mapping import joint_angles_from_motor_positions


class SimulatedArm:
    def __init__(self):
        self._positions = [0.0] * 6
        self._speeds = [0.0] * 6
        self._last_update = time.monotonic()
        self._lock = asyncio.Lock()
        self._stopped = False

    def current_positions(self):
        """Advance constant-speed motors to now and return all positions."""
        now = time.monotonic()
        elapsed = now - self._last_update
        self._last_update = now
        for index, speed in enumerate(self._speeds):
            self._positions[index] += speed * elapsed
        return tuple(self._positions)

    async def read_motor_position(self, motor_index):
        self._validate_motor_index(motor_index)
        return self.current_positions()[motor_index]

    async def set_motor_speed(self, motor_index, speed_user):
        self._validate_motor_index(motor_index)
        if self._stopped:
            raise RuntimeError("Simulated arm is stopped")
        self.current_positions()
        self._speeds[motor_index] = float(speed_user)

    async def stop_motor(self, motor_index):
        self._validate_motor_index(motor_index)
        self.current_positions()
        self._speeds[motor_index] = 0.0

    async def initialize(self):
        return None

    async def read_positions(self):
        async with self._lock:
            return self.current_positions()

    async def move_motor_to(self, motor_index, target_position, speed_user):
        self._validate_motor_index(motor_index)
        async with self._lock:
            if self._stopped:
                raise RuntimeError("Simulated arm is stopped")
            self._positions[motor_index] = float(target_position)

    async def move_all_to(self, target_positions, speeds_user):
        if len(target_positions) != 6 or len(speeds_user) != 6:
            raise ValueError("Six motor positions and speeds are required")
        async with self._lock:
            if self._stopped:
                raise RuntimeError("Simulated arm is stopped")
            self._positions[:] = [float(position) for position in target_positions]

    async def emergency_stop(self):
        async with self._lock:
            self.current_positions()
            self._speeds = [0.0] * 6
            self._stopped = True
        return ()

    async def reset_stop(self):
        async with self._lock:
            self._stopped = False

    async def close(self):
        return None

    @staticmethod
    def _validate_motor_index(motor_index):
        if not 0 <= motor_index < 6:
            raise ValueError("Motor index must be from 0 to 5")


class SimulatedHomeSensors:
    """Virtual KY-003s whose window sits 5-7 degrees from zero in the scan direction."""

    def __init__(self, arm, config, window_degrees=(5.0, 7.0)):
        self._arm = arm
        self._config = config
        self._window = window_degrees

    def has_sensor(self, joint_index):
        return self._config.home_sensor_gpio_pins[joint_index] is not None

    def is_active(self, joint_index):
        if not self.has_sensor(joint_index):
            raise ValueError(f"Joint {joint_index + 1} has no home sensor")
        angle = joint_angles_from_motor_positions(
            self._arm.current_positions(),
            gear_ratios=self._config.joint_gear_ratios,
            direction_signs=self._config.motor_direction_signs,
            zero_offsets_degrees=(0.0,) * 6,
        )[joint_index]
        direction = self._config.home_scan_directions[joint_index]
        low, high = sorted(direction * edge for edge in self._window)
        return low <= angle <= high

    def close(self):
        return None


class SimulatedGripper:
    def __init__(self, initial_angle=90.0):
        self.angle = float(initial_angle)
        self._stopped = False

    async def initialize(self):
        return None

    async def move_by(self, degrees, speed_percent):
        if self._stopped:
            raise RuntimeError("Simulated gripper is stopped")
        self.angle = max(0.0, min(180.0, self.angle + float(degrees)))
        return self.angle

    async def emergency_stop(self):
        self._stopped = True

    async def reset_stop(self):
        self._stopped = False

    async def close(self):
        return None
