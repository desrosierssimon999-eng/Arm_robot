"""Application runtime assembly for simulation and Raspberry Pi hardware."""

from pathlib import Path

from .config import RobotConfig
from .hardware.pca9685 import Pca9685Board, Pca9685Gripper
from .hardware.simulation import SimulatedArm, SimulatedGripper, SimulatedHomeSensors
from .services.async_loop import AsyncLoopRunner
from .services.calibration import CalibrationStore
from .services.motion import MotionService
from .services.settings import ControlSettings


class RobotRuntime:
    def __init__(
        self,
        config,
        arm,
        gripper,
        camera_follower=None,
        camera2_follower=None,
        home_sensors=None,
    ):
        self.config = config
        self.arm = arm
        self.gripper = gripper
        self.camera_follower = camera_follower
        self.camera2_follower = camera2_follower
        self.settings = ControlSettings(config)
        self.runner = AsyncLoopRunner()
        self.motion = MotionService(
            arm,
            gripper,
            config,
            self.settings,
            CalibrationStore(config.calibration_path),
            home_sensors,
        )
        self.runner.start()
        try:
            self.runner.submit(self.motion.initialize(), timeout=30)
            if self.camera_follower is not None:
                self.camera_follower.start()
            if self.camera2_follower is not None:
                self.camera2_follower.start()
        except Exception as initialization_error:
            for camera in (self.camera2_follower, self.camera_follower):
                if camera is not None:
                    try:
                        camera.close()
                    except Exception as cleanup_error:
                        initialization_error.add_note(f"Camera cleanup also failed: {cleanup_error}")
            try:
                self.submit(self.motion.close(), timeout=10)
            except Exception as cleanup_error:
                initialization_error.add_note(
                    f"Hardware cleanup after initialization failure also failed: "
                    f"{cleanup_error}"
                )
            try:
                self.runner.stop()
            except Exception as stop_error:
                initialization_error.add_note(
                    f"Async loop shutdown after initialization failure also failed: "
                    f"{stop_error}"
                )
            raise

    def submit(self, coroutine, timeout=None):
        return self.runner.submit(coroutine, timeout=timeout)

    def close(self):
        if not self.runner.is_running:
            return
        try:
            try:
                if self.camera2_follower is not None:
                    self.camera2_follower.close()
            finally:
                if self.camera_follower is not None:
                    self.camera_follower.close()
        finally:
            try:
                self.submit(self.motion.close(), timeout=10)
            finally:
                self.runner.stop()


def create_simulated_runtime(config=None):
    config = config or RobotConfig(
        mode="simulation",
        calibration_path=Path("data/simulation-calibration.json"),
    )
    if config.mode != "simulation":
        raise ValueError("Simulation runtime requires ROBOT_MODE=simulation")
    arm = SimulatedArm()
    return RobotRuntime(
        config,
        arm,
        SimulatedGripper(),
        home_sensors=SimulatedHomeSensors(arm, config),
    )


def create_hardware_runtime(config):
    if config.mode != "hardware":
        raise ValueError("Hardware runtime requires ROBOT_MODE=hardware")
    config.validate_hardware_deployment()
    from .hardware.home_sensors import RpiGpioHomeSensors
    from .hardware.mks_can import MksCanArm
    from .services.bottle_camera import BottleCameraService

    board = Pca9685Board()
    gripper = Pca9685Gripper(
        channel=config.servo_channel,
        increment_default=config.motor_increment_defaults[6],
        board=board,
    )
    camera_follower = (
        BottleCameraService(config, board=board) if config.camera_enabled else None
    )
    camera2_follower = (
        BottleCameraService(config, camera_number=2, board=board)
        if config.camera2_enabled
        else None
    )
    home_sensors = (
        RpiGpioHomeSensors(config.home_sensor_gpio_pins)
        if any(pin is not None for pin in config.home_sensor_gpio_pins)
        else None
    )
    return RobotRuntime(
        config,
        MksCanArm(config),
        gripper,
        camera_follower,
        camera2_follower,
        home_sensors,
    )
