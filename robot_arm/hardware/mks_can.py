"""MKS servo CAN adapter; imports the vendor package only in hardware mode."""

import asyncio


class MksCanArm:
    def __init__(self, config):
        self.config = config
        self.interface = None
        self.axes = ()

    async def initialize(self):
        from mks_servo_can import Axis, CANInterface, RotaryKinematics, const

        interface = CANInterface(
            use_simulator=False,
            interface_type="socketcan",
            channel=self.config.can_channel,
            bitrate=self.config.can_bitrate,
        )
        self.interface = interface
        await interface.connect()
        kinematics = RotaryKinematics(
            steps_per_revolution=const.ENCODER_PULSES_PER_REVOLUTION
        )
        self.axes = tuple(
            Axis(
                interface,
                motor_can_id=motor_id,
                name=f"MKS_Motor_{motor_id}",
                kinematics=kinematics,
            )
            for motor_id in range(1, 7)
        )
        try:
            for axis in self.axes:
                await axis.initialize(calibrate=False, home=False)
                await axis.enable_motor()
        except Exception:
            await self.emergency_stop()
            await self.close()
            raise

    async def read_positions(self):
        self._require_initialized()
        return tuple(
            await asyncio.gather(
                *(axis.get_current_position_user() for axis in self.axes)
            )
        )

    async def read_motor_position(self, motor_index):
        self._validate_motor_index(motor_index)
        self._require_initialized()
        return await self.axes[motor_index].get_current_position_user()

    async def set_motor_speed(self, motor_index, speed_user):
        self._validate_motor_index(motor_index)
        self._require_initialized()
        await self.axes[motor_index].set_speed_user(speed_user)

    async def stop_motor(self, motor_index):
        self._validate_motor_index(motor_index)
        self._require_initialized()
        await self.axes[motor_index].stop_motor()

    async def move_motor_to(self, motor_index, target_position, speed_user):
        self._validate_motor_index(motor_index)
        self._require_initialized()
        await self.axes[motor_index].move_to_position_abs_user(
            target_position,
            speed_user=speed_user,
            wait=True,
        )

    async def move_all_to(self, target_positions, speeds_user):
        if len(target_positions) != 6 or len(speeds_user) != 6:
            raise ValueError("Six motor positions and speeds are required")
        self._require_initialized()
        await asyncio.gather(
            *(
                axis.move_to_position_abs_user(
                    target,
                    speed_user=speed,
                    wait=True,
                )
                for axis, target, speed in zip(
                    self.axes, target_positions, speeds_user
                )
            )
        )

    async def emergency_stop(self):
        if not self.axes:
            return ("CAN axes are not initialized",)
        results = await asyncio.gather(
            *(axis.emergency_stop() for axis in self.axes),
            return_exceptions=True,
        )
        return tuple(
            f"Motor {index + 1}: {result}"
            for index, result in enumerate(results)
            if isinstance(result, BaseException)
        )

    async def close(self):
        if self.interface is not None and self.interface.is_connected:
            await self.interface.disconnect()
        self.axes = ()
        self.interface = None

    def _require_initialized(self):
        if self.interface is None or not self.axes:
            raise RuntimeError("CAN arm is not initialized")

    @staticmethod
    def _validate_motor_index(motor_index):
        if not 0 <= motor_index < 6:
            raise ValueError("Motor index must be from 0 to 5")
