"""Joint-space KY-003 homing: find both sensor edges, then center the joint on them.

Based on explo/ky003_home.py, but each sensor belongs to a joint. The joint axis
maps joint motion onto the motors that drive it, so the differential wrist
(J5/J6 sharing M5 and M6) uses the same scan as J1-J4.
"""

import asyncio
import logging
import time

from ..kinematics.motor_mapping import (
    joint_angles_from_motor_positions,
    motor_positions_for_joint_angles,
)


_LOGGER = logging.getLogger(__name__)


class HomingError(RuntimeError):
    pass


class ArmJointAxis:
    def __init__(self, arm, joint_index, gear_ratios, direction_signs):
        if not 0 <= joint_index < 6:
            raise ValueError("Joint index must be from 0 to 5")
        self._arm = arm
        self._joint_index = joint_index
        self._gear_ratios = gear_ratios
        self._direction_signs = direction_signs
        unit_move = [0.0] * 6
        unit_move[joint_index] = 1.0
        motor_per_degree = motor_positions_for_joint_angles(
            unit_move,
            gear_ratios=gear_ratios,
            direction_signs=direction_signs,
            zero_offsets_degrees=(0.0,) * 6,
        )
        self._motors = tuple(
            (index, ratio)
            for index, ratio in enumerate(motor_per_degree)
            if ratio != 0.0
        )

    async def _read_motors(self):
        values = await asyncio.gather(
            *(self._arm.read_motor_position(index) for index, _ in self._motors)
        )
        positions = [0.0] * 6
        for (index, _), value in zip(self._motors, values):
            positions[index] = value
        return positions

    def _angle_of(self, positions):
        return joint_angles_from_motor_positions(
            positions,
            gear_ratios=self._gear_ratios,
            direction_signs=self._direction_signs,
            zero_offsets_degrees=(0.0,) * 6,
        )[self._joint_index]

    async def angle(self):
        return self._angle_of(await self._read_motors())

    async def set_speed(self, degrees_per_second):
        await asyncio.gather(
            *(
                self._arm.set_motor_speed(index, ratio * degrees_per_second)
                for index, ratio in self._motors
            )
        )

    async def stop(self):
        results = await asyncio.gather(
            *(self._arm.stop_motor(index) for index, _ in self._motors),
            return_exceptions=True,
        )
        for result in results:
            if isinstance(result, BaseException):
                raise result

    async def move_to(self, target_angle, speed_degrees_per_second):
        positions = await self._read_motors()
        delta = target_angle - self._angle_of(positions)
        await asyncio.gather(
            *(
                self._arm.move_motor_to(
                    index,
                    positions[index] + ratio * delta,
                    abs(ratio) * speed_degrees_per_second,
                )
                for index, ratio in self._motors
            )
        )
        return await self.angle()


async def _sensor_is_active(is_active, settings, sleep):
    for sample_index in range(settings.debounce_samples):
        if not is_active():
            return False
        if sample_index + 1 < settings.debounce_samples:
            await sleep(settings.poll_interval_seconds)
    return True


async def scan_until_home(
    axis, is_active, settings, direction, *, sleep, monotonic, check_stop, output
):
    start_angle = await axis.angle()
    if await _sensor_is_active(is_active, settings, sleep):
        output("Home sensor is active at the starting position.")
        return start_angle

    commanded_travel = 0.0
    angle = start_angle
    while commanded_travel < settings.max_seek_degrees:
        check_stop()
        segment_degrees = min(
            settings.coarse_step_degrees,
            settings.max_seek_degrees - commanded_travel,
        )
        output(
            f"Coarse seek: {direction:+d} direction, up to {segment_degrees:.2f} "
            f"degrees at {settings.speed_degrees_per_second:.2f} degrees/second."
        )
        await axis.set_speed(direction * settings.speed_degrees_per_second)
        active_samples = 0
        found = False
        deadline = monotonic() + segment_degrees / settings.speed_degrees_per_second
        try:
            while monotonic() < deadline:
                check_stop()
                if is_active():
                    active_samples += 1
                    if active_samples >= settings.debounce_samples:
                        found = True
                        break
                else:
                    active_samples = 0
                await sleep(settings.poll_interval_seconds)
        finally:
            await axis.stop()

        angle = await axis.angle()
        commanded_travel += segment_degrees
        if found:
            return angle

    raise HomingError(
        f"Home sensor was not found within {settings.max_seek_degrees:.1f} "
        f"degrees (measured travel {abs(angle - start_angle):.2f} degrees)."
    )


async def locate_sensor_edges(
    axis,
    is_active,
    settings,
    direction,
    *,
    sleep=asyncio.sleep,
    monotonic=time.monotonic,
    check_stop=lambda: None,
    output=_LOGGER.info,
):
    speed = settings.speed_degrees_per_second
    hit_angle = await scan_until_home(
        axis,
        is_active,
        settings,
        direction,
        sleep=sleep,
        monotonic=monotonic,
        check_stop=check_stop,
        output=output,
    )

    backoff_direction = -direction
    angle = await axis.move_to(
        hit_angle + backoff_direction * settings.backoff_degrees, speed
    )
    backoff_travel = abs(angle - hit_angle)
    output(f"Backed off {backoff_travel:.2f} degrees from the first sensor hit.")

    while await _sensor_is_active(is_active, settings, sleep):
        check_stop()
        if backoff_travel >= settings.max_edge_search_degrees:
            raise HomingError("Could not back out of the active sensor window")
        previous_angle = angle
        angle = await axis.move_to(
            previous_angle + backoff_direction * settings.fine_step_degrees, speed
        )
        backoff_travel += abs(angle - previous_angle)

    output("Sensor is clear; scanning forward in fine increments for its start edge.")
    previous_angle = angle
    edge_search_travel = 0.0
    start_edge = None
    while edge_search_travel < settings.max_edge_search_degrees:
        check_stop()
        angle = await axis.move_to(
            previous_angle + direction * settings.fine_step_degrees, speed
        )
        edge_search_travel += abs(angle - previous_angle)
        if await _sensor_is_active(is_active, settings, sleep):
            start_edge = (previous_angle + angle) / 2
            previous_angle = angle
            break
        previous_angle = angle
    else:
        raise HomingError("Could not find the sensor start edge")

    output("Start edge found; scanning through the sensor window in fine increments.")
    sensor_width = 0.0
    end_edge = None
    while sensor_width < settings.max_edge_search_degrees:
        check_stop()
        angle = await axis.move_to(
            previous_angle + direction * settings.fine_step_degrees, speed
        )
        sensor_width += abs(angle - previous_angle)
        if not await _sensor_is_active(is_active, settings, sleep):
            end_edge = (previous_angle + angle) / 2
            break
        previous_angle = angle
    else:
        raise HomingError("Could not find the sensor end edge within the limit")

    center_angle = await axis.move_to((start_edge + end_edge) / 2, speed)
    return {
        "start_joint_angle": start_edge,
        "end_joint_angle": end_edge,
        "center_joint_angle": center_angle,
        "sensor_width_degrees": abs(end_edge - start_edge),
    }


async def home_joint(axis, is_active, settings, direction, **options):
    try:
        return await locate_sensor_edges(
            axis, is_active, settings, direction, **options
        )
    finally:
        await axis.stop()
