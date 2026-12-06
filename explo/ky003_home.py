"""Find both edges of an active-low KY-003 home sensor on MKS motor 1."""

import argparse
import asyncio
from dataclasses import dataclass
import math
import os
from pathlib import Path
import sys
import time


@dataclass(frozen=True)
class HomeScanSettings:
    sensor_pin: int = 17
    direction: int = 1
    coarse_step_degrees: float = 10.0
    speed_degrees_per_second: float = 10.0
    backoff_degrees: float = 2.0
    fine_step_degrees: float = 0.5
    max_seek_degrees: float = 180.0
    max_edge_search_degrees: float = 45.0
    poll_interval_seconds: float = 0.01
    debounce_samples: int = 3

    def __post_init__(self):
        if self.sensor_pin < 0:
            raise ValueError("HOME_SENSOR_GPIO_PIN must be non-negative")
        if self.direction not in (-1, 1):
            raise ValueError("HOME_SCAN_DIRECTION must be 1 or -1")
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
                sensor_pin=int(os.getenv("HOME_SENSOR_GPIO_PIN", "17")),
                direction=int(os.getenv("HOME_SCAN_DIRECTION", "1")),
                coarse_step_degrees=float(
                    os.getenv("HOME_COARSE_STEP_DEGREES", "10")
                ),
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


def joint_angle_from_motor_position(motor_position, gear_ratio, direction_sign):
    return float(motor_position) * direction_sign / gear_ratio


def motor_position_from_joint_angle(joint_angle, gear_ratio, direction_sign):
    return float(joint_angle) * gear_ratio * direction_sign


async def sensor_is_active(gpio, settings, sleep=asyncio.sleep):
    for sample_index in range(settings.debounce_samples):
        if gpio.input(settings.sensor_pin) != 0:
            return False
        if sample_index + 1 < settings.debounce_samples:
            await sleep(settings.poll_interval_seconds)
    return True


async def scan_until_home(
    axis,
    gpio,
    settings,
    start_motor_position,
    gear_ratio,
    direction_sign,
    *,
    sleep=asyncio.sleep,
    monotonic=time.monotonic,
    output=print,
):
    start_joint_angle = joint_angle_from_motor_position(
        start_motor_position, gear_ratio, direction_sign
    )
    speed_user = (
        settings.direction
        * direction_sign
        * settings.speed_degrees_per_second
        * gear_ratio
    )
    commanded_travel = 0.0
    current_motor_position = start_motor_position

    if await sensor_is_active(gpio, settings, sleep):
        output("Home sensor is active at the starting position.")
        return current_motor_position

    while commanded_travel < settings.max_seek_degrees:
        segment_degrees = min(
            settings.coarse_step_degrees,
            settings.max_seek_degrees - commanded_travel,
        )
        segment_duration = segment_degrees / settings.speed_degrees_per_second
        output(
            f"Coarse seek: {settings.direction:+d} direction, "
            f"up to {segment_degrees:.2f} degrees at "
            f"{settings.speed_degrees_per_second:.2f} degrees/second."
        )
        await axis.set_speed_user(speed_user)
        active_samples = 0
        found = False
        deadline = monotonic() + segment_duration
        try:
            while monotonic() < deadline:
                if gpio.input(settings.sensor_pin) == 0:
                    active_samples += 1
                    if active_samples >= settings.debounce_samples:
                        found = True
                        break
                else:
                    active_samples = 0
                await sleep(settings.poll_interval_seconds)
        finally:
            await axis.stop_motor()

        current_motor_position = await axis.get_current_position_user()
        commanded_travel += segment_degrees
        if found:
            return current_motor_position

    current_joint_angle = joint_angle_from_motor_position(
        current_motor_position, gear_ratio, direction_sign
    )
    actual_travel = abs(current_joint_angle - start_joint_angle)
    raise TimeoutError(
        f"Home sensor was not found within {settings.max_seek_degrees:.1f} "
        f"degrees (measured travel {actual_travel:.2f} degrees)."
    )


async def move_joint_to(
    axis,
    target_joint_angle,
    gear_ratio,
    direction_sign,
    speed_degrees_per_second,
):
    target_motor_position = motor_position_from_joint_angle(
        target_joint_angle,
        gear_ratio,
        direction_sign,
    )
    await axis.move_to_position_abs_user(
        target_motor_position,
        speed_user=speed_degrees_per_second * gear_ratio,
        wait=True,
    )
    return await axis.get_current_position_user()


async def locate_sensor_edges(
    axis,
    gpio,
    settings,
    gear_ratio,
    direction_sign,
    *,
    sleep=asyncio.sleep,
    monotonic=time.monotonic,
    output=print,
):
    current_motor_position = await axis.get_current_position_user()
    hit_motor_position = await scan_until_home(
        axis,
        gpio,
        settings,
        current_motor_position,
        gear_ratio,
        direction_sign,
        sleep=sleep,
        monotonic=monotonic,
        output=output,
    )
    hit_joint_angle = joint_angle_from_motor_position(
        hit_motor_position, gear_ratio, direction_sign
    )

    backoff_direction = -settings.direction
    backoff_target = hit_joint_angle + backoff_direction * settings.backoff_degrees
    current_motor_position = await move_joint_to(
        axis,
        backoff_target,
        gear_ratio,
        direction_sign,
        settings.speed_degrees_per_second,
    )
    backoff_travel = abs(
        joint_angle_from_motor_position(
            current_motor_position, gear_ratio, direction_sign
        )
        - hit_joint_angle
    )
    output(
        f"Backed off {backoff_travel:.2f} degrees from the first sensor hit."
    )

    while await sensor_is_active(gpio, settings, sleep):
        if backoff_travel >= settings.max_edge_search_degrees:
            raise TimeoutError("Could not back out of the active sensor window")
        previous_motor_position = current_motor_position
        previous_angle = joint_angle_from_motor_position(
            previous_motor_position, gear_ratio, direction_sign
        )
        current_motor_position = await move_joint_to(
            axis,
            previous_angle + backoff_direction * settings.fine_step_degrees,
            gear_ratio,
            direction_sign,
            settings.speed_degrees_per_second,
        )
        backoff_travel += abs(
            joint_angle_from_motor_position(
                current_motor_position, gear_ratio, direction_sign
            )
            - previous_angle
        )

    output("Sensor is clear; scanning forward in fine increments for its start edge.")
    previous_motor_position = current_motor_position
    edge_search_travel = 0.0
    start_edge_motor_position = None
    end_edge_motor_position = None

    while edge_search_travel < settings.max_edge_search_degrees:
        previous_angle = joint_angle_from_motor_position(
            previous_motor_position, gear_ratio, direction_sign
        )
        current_motor_position = await move_joint_to(
            axis,
            previous_angle + settings.direction * settings.fine_step_degrees,
            gear_ratio,
            direction_sign,
            settings.speed_degrees_per_second,
        )
        current_angle = joint_angle_from_motor_position(
            current_motor_position, gear_ratio, direction_sign
        )
        edge_search_travel += abs(current_angle - previous_angle)

        if await sensor_is_active(gpio, settings, sleep):
            start_edge_motor_position = (
                previous_motor_position + current_motor_position
            ) / 2
            previous_motor_position = current_motor_position
            break
        previous_motor_position = current_motor_position
    else:
        raise TimeoutError("Could not find the sensor start edge")

    output("Start edge found; scanning through the sensor window in fine increments.")
    sensor_width = 0.0
    while sensor_width < settings.max_edge_search_degrees:
        previous_angle = joint_angle_from_motor_position(
            previous_motor_position, gear_ratio, direction_sign
        )
        current_motor_position = await move_joint_to(
            axis,
            previous_angle + settings.direction * settings.fine_step_degrees,
            gear_ratio,
            direction_sign,
            settings.speed_degrees_per_second,
        )
        current_angle = joint_angle_from_motor_position(
            current_motor_position, gear_ratio, direction_sign
        )
        step_distance = abs(current_angle - previous_angle)
        sensor_width += step_distance

        if not await sensor_is_active(gpio, settings, sleep):
            end_edge_motor_position = (
                previous_motor_position + current_motor_position
            ) / 2
            break
        previous_motor_position = current_motor_position
    else:
        raise TimeoutError("Could not find the sensor end edge within the limit")

    start_edge_angle = joint_angle_from_motor_position(
        start_edge_motor_position, gear_ratio, direction_sign
    )
    end_edge_angle = joint_angle_from_motor_position(
        end_edge_motor_position, gear_ratio, direction_sign
    )
    midpoint_angle = (start_edge_angle + end_edge_angle) / 2
    midpoint_motor_position = motor_position_from_joint_angle(
        midpoint_angle,
        gear_ratio,
        direction_sign,
    )
    await axis.move_to_position_abs_user(
        midpoint_motor_position,
        speed_user=settings.speed_degrees_per_second * gear_ratio,
        wait=True,
    )
    center_motor_position = await axis.get_current_position_user()
    center_angle = joint_angle_from_motor_position(
        center_motor_position, gear_ratio, direction_sign
    )

    return {
        "start_motor_position": start_edge_motor_position,
        "end_motor_position": end_edge_motor_position,
        "center_motor_position": center_motor_position,
        "start_joint_angle": start_edge_angle,
        "end_joint_angle": end_edge_angle,
        "center_joint_angle": center_angle,
        "sensor_width_degrees": abs(end_edge_angle - start_edge_angle),
    }


async def run_home_scan(settings, config, gpio, output=print):
    from robot_arm.hardware.mks_can import MksCanArm

    if config.mode != "hardware":
        raise RuntimeError(
            "Home scanning moves physical hardware; set ROBOT_MODE=hardware explicitly"
        )

    arm = MksCanArm(config)
    axis = None
    try:
        await arm.initialize()
        axis = arm.axes[0]
        gear_ratio = config.joint_gear_ratios[0]
        direction_sign = config.motor_direction_signs[0]
        output(
            f"Homing M1 on BCM GPIO {settings.sensor_pin}; sensor is active-low. "
            f"Scan direction={settings.direction:+d}, "
            f"speed={settings.speed_degrees_per_second:.2f} deg/s, "
            f"coarse step={settings.coarse_step_degrees:.2f} deg, "
            f"backoff={settings.backoff_degrees:.2f} deg, "
            f"fine step={settings.fine_step_degrees:.2f} deg."
        )
        result = await locate_sensor_edges(
            axis,
            gpio,
            settings,
            gear_ratio,
            direction_sign,
            output=output,
        )
        output(
            f"Sensor start: J1 {result['start_joint_angle']:.3f} deg "
            f"(M1 {result['start_motor_position']:.3f} user units)"
        )
        output(
            f"Sensor end: J1 {result['end_joint_angle']:.3f} deg "
            f"(M1 {result['end_motor_position']:.3f} user units)"
        )
        output(f"Sensor width: {result['sensor_width_degrees']:.3f} deg")
        output(
            f"Centered on sensor: J1 {result['center_joint_angle']:.3f} deg "
            f"(M1 {result['center_motor_position']:.3f} user units)"
        )
        return result
    finally:
        if axis is not None:
            await axis.stop_motor()
        await arm.close()


def main():
    import RPi.GPIO as GPIO

    project_root = str(Path(__file__).resolve().parents[1])
    if project_root not in sys.path:
        sys.path.insert(0, project_root)
    from robot_arm.config import RobotConfig

    parser = argparse.ArgumentParser(
        description="Find the KY-003 sensor edges and center MKS motor 1 on them."
    )
    parser.add_argument(
        "--confirm",
        action="store_true",
        help="Confirm that the arm is clear and you want to move M1",
    )
    args = parser.parse_args()
    if not args.confirm:
        parser.error("physical homing is disabled unless --confirm is provided")

    settings = HomeScanSettings.from_env()
    config = RobotConfig.from_env()
    if config.mode != "hardware":
        parser.error("set ROBOT_MODE=hardware before running physical homing")

    GPIO.setmode(GPIO.BCM)
    GPIO.setup(settings.sensor_pin, GPIO.IN, pull_up_down=GPIO.PUD_UP)
    try:
        asyncio.run(run_home_scan(settings, config, GPIO))
    finally:
        GPIO.cleanup(settings.sensor_pin)


if __name__ == "__main__":
    main()