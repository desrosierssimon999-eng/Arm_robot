"""In-memory hardware substitutes for tests and safe UI development."""

import asyncio


class SimulatedArm:
    def __init__(self):
        self._positions = [0.0] * 6
        self._lock = asyncio.Lock()
        self._stopped = False

    async def initialize(self):
        return None

    async def read_positions(self):
        async with self._lock:
            return tuple(self._positions)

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
