"""PCA9685 gripper adapter with blocking I2C work kept off the asyncio loop."""

import asyncio
import threading


class Pca9685Gripper:
    def __init__(self, channel, initial_angle=90.0, increment_default=50.0):
        self.channel = channel
        self.angle = float(initial_angle)
        self.increment_default = float(increment_default)
        self._kit = None
        self._lock = threading.Lock()
        self._stop_event = threading.Event()

    async def initialize(self):
        await asyncio.to_thread(self._initialize_blocking)

    def _initialize_blocking(self):
        from adafruit_servokit import ServoKit

        kit = ServoKit(channels=16)
        kit.servo[self.channel].actuation_range = 180
        kit.servo[self.channel].angle = self.angle
        self._kit = kit

    async def move_by(self, degrees, speed_percent):
        if self._kit is None:
            raise RuntimeError("PCA9685 gripper is not initialized")
        return await asyncio.to_thread(
            self._move_blocking, float(degrees), int(speed_percent)
        )

    def _move_blocking(self, degrees, speed_percent):
        if not 10 <= speed_percent <= 100:
            raise ValueError("Gripper speed must be from 10 to 100 percent")
        with self._lock:
            if self._stop_event.is_set():
                raise RuntimeError("Gripper is software-stopped")
            target = max(0.0, min(180.0, self.angle + degrees))
            distance = abs(target - self.angle)
            if distance == 0:
                return self.angle
            direction = 1.0 if target > self.angle else -1.0
            duration = (
                0.5
                * distance
                / self.increment_default
                * (100.0 / speed_percent)
            )
            interval = duration / distance
            for _ in range(int(distance)):
                if self._stop_event.is_set():
                    break
                next_angle = self.angle + direction
                self._kit.servo[self.channel].angle = next_angle
                self.angle = next_angle
                threading.Event().wait(interval)
            return self.angle

    async def emergency_stop(self):
        self._stop_event.set()

    async def reset_stop(self):
        self._stop_event.clear()

    async def close(self):
        self._kit = None
