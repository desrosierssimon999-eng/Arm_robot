"""Serialized robot motion, calibration, preview, and software-stop behavior."""

import asyncio
import logging
import math

from ..kinematics import (
    forward_kinematics_xyz,
    forward_kinematics_points,
    grasp_orientation,
    inverse_kinematics_pose,
    inverse_kinematics_xyz,
    tool_rotation_from_direction,
)
from ..kinematics.motor_mapping import (
    joint_angles_from_motor_positions,
    motor_positions_for_joint_angles,
)
from .calibration import CalibrationManager
from .homing import ArmJointAxis, HomingError, home_joint
from .saved_motor_position import SavedMotorPositionStore


_LOGGER = logging.getLogger(__name__)


class RobotNotReadyError(RuntimeError):
    pass


class SoftwareStopLatchedError(RuntimeError):
    pass


class SoftwareStopError(RuntimeError):
    def __init__(self, failures):
        self.failures = tuple(failures)
        super().__init__("; ".join(self.failures))


_MANUAL_MOVES = {
    "forward": ((0, 1, 1),),
    "backward": ((0, -1, 1),),
    "upward": ((1, -1, 2),),
    "downward": ((1, 1, 2),),
    "upward2": ((2, -1, 3),),
    "downward2": ((2, 1, 3),),
    "rot_clockwise": ((3, 1, 4),),
    "rot_counter_clockwise": ((3, -1, 4),),
    "rot_clockwise2": ((4, 1, 5), (5, -1, 5)),
    "rot_counter_clockwise2": ((4, -1, 5), (5, 1, 5)),
    "rot_clockwise3": ((4, 1, 6), (5, 1, 6)),
    "rot_counter_clockwise3": ((4, -1, 6), (5, -1, 6)),
}


class MotionService:
    def __init__(
        self, arm, gripper, config, settings, calibration_store, home_sensors=None
    ):
        self.arm = arm
        self.gripper = gripper
        self.home_sensors = home_sensors
        self.config = config
        self.settings = settings
        self.calibration = CalibrationManager(calibration_store, config)
        self._motion_lock = asyncio.Lock()
        self._stop_lock = asyncio.Lock()
        self._stop_latched = False
        self.saved_motor_position_store = SavedMotorPositionStore(
            config.saved_motor_positions_path
        )

    async def initialize(self):
        await self.arm.initialize()
        await self.gripper.initialize()

    async def close(self):
        stop_error = None
        try:
            await self.emergency_stop()
        except Exception as error:
            stop_error = error

        async with self._motion_lock:
            cleanup_results = await asyncio.gather(
                self.gripper.close(),
                self.arm.close(),
                self._close_home_sensors(),
                return_exceptions=True,
            )
        cleanup_errors = tuple(
            result for result in cleanup_results if isinstance(result, BaseException)
        )
        if stop_error is not None:
            if cleanup_errors:
                stop_error.add_note(
                    "Hardware cleanup also failed: "
                    + "; ".join(str(error) for error in cleanup_errors)
                )
            raise stop_error
        if cleanup_errors:
            first_error = cleanup_errors[0]
            if len(cleanup_errors) > 1:
                first_error.add_note(
                    "Additional hardware cleanup failures: "
                    + "; ".join(str(error) for error in cleanup_errors[1:])
                )
            raise first_error

    async def _close_home_sensors(self):
        if self.home_sensors is not None:
            self.home_sensors.close()

    async def status(self):
        return {
            "mode": self.config.mode,
            "software_stop_latched": self._stop_latched,
            "hardware_estop_installed": False,
            "calibration": self.calibration.status(),
        }

    async def read_robot_state(self):
        async with self._motion_lock:
            self._ensure_motion_available()
            offsets = self.calibration.active_offsets_degrees
            if offsets is None:
                raise RobotNotReadyError(
                    "Capture or confirm DH-zero calibration before reading live pose"
                )
            motor_positions = await self.arm.read_positions()
            joint_degrees = self._joint_angles(motor_positions, offsets)
            joint_radians = tuple(math.radians(value) for value in joint_degrees)
            points = forward_kinematics_points(joint_radians)
            return {
                "points": points,
                "joint_degrees": joint_degrees,
                "xyz": points[-1],
            }

    async def read_motor_positions(self):
        async with self._motion_lock:
            motor_positions = await self.arm.read_positions()
            motor_degrees = tuple(
                position * sign / ratio
                for position, sign, ratio in zip(
                    motor_positions,
                    self.config.motor_direction_signs,
                    self.config.joint_gear_ratios,
                )
            )
            return {
                "motor_positions_units": motor_positions,
                "motor_equivalent_degrees": motor_degrees,
                "gripper_commanded_degrees": self.gripper.angle,
            }

    async def saved_motor_position_status(self):
        record = self.saved_motor_position_store.load()
        if record is None:
            return {"available": False, "saved_at": None}
        self._validate_saved_motor_position(record)
        return {"available": True, "saved_at": record.saved_at}

    async def save_motor_positions(self):
        async with self._motion_lock:
            motor_positions = await self.arm.read_positions()
            record = self.saved_motor_position_store.save(
                motor_positions,
                self.config.motor_direction_signs,
                self.config.joint_gear_ratios,
            )
            return {
                "available": True,
                "saved_at": record.saved_at,
                "motor_positions_units": record.motor_positions_units,
            }

    async def set_saved_motor_positions(self, operator_confirmed):
        if operator_confirmed is not True:
            raise ValueError("Explicit operator confirmation is required")
        async with self._motion_lock:
            self._ensure_motion_available()
            record = self.saved_motor_position_store.load()
            if record is None:
                raise ValueError("No saved motor position is available")
            self._validate_saved_motor_position(record)

            speeds_user = tuple(
                self._cartesian_motor_speed(index, ratio)
                for index, ratio in enumerate(self.config.joint_gear_ratios)
            )
            await self._move_or_stop(
                self.arm.move_all_to(record.motor_positions_units, speeds_user)
            )
            return {
                "motor_positions_units": record.motor_positions_units,
                "saved_at": record.saved_at,
            }

    async def capture_dh_zero(self):
        async with self._motion_lock:
            self._ensure_motion_available()
            motor_positions = await self.arm.read_positions()
            offsets = self.calibration.capture_from_motor_positions(motor_positions)
            joint_degrees = self._joint_angles(motor_positions, offsets)
            points = forward_kinematics_points(
                tuple(math.radians(value) for value in joint_degrees)
            )
            return {
                "zero_offsets_degrees": offsets,
                "joint_degrees": joint_degrees,
                "points": points,
                "xyz": points[-1],
                "calibration": self.calibration.status(),
            }

    @property
    def homing_joints(self):
        if self.home_sensors is None:
            return ()
        return tuple(
            joint_number
            for joint_number in range(1, 7)
            if self.home_sensors.has_sensor(joint_number - 1)
        )

    async def home_joints(self, joints, operator_confirmed):
        if operator_confirmed is not True:
            raise ValueError("Explicit operator confirmation is required")
        if joints is None:
            selected = self.homing_joints
        else:
            if (
                not isinstance(joints, list)
                or any(type(joint) is not int for joint in joints)
                or any(joint not in range(1, 7) for joint in joints)
                or len(set(joints)) != len(joints)
            ):
                raise ValueError("joints must be a list of distinct joint numbers from 1 to 6")
            selected = tuple(sorted(joints))
        missing = [joint for joint in selected if joint not in self.homing_joints]
        if missing:
            raise ValueError(
                "No home sensor is configured for joint "
                + ", ".join(str(joint) for joint in missing)
            )
        if not selected:
            raise ValueError("No joint has a home sensor configured")

        async with self._motion_lock:
            self._ensure_motion_available()
            return await self._move_or_stop(
                self._home_selected_joints(selected),
                expected_errors=(HomingError, SoftwareStopLatchedError),
            )

    async def _home_selected_joints(self, joints):
        results = []
        for joint_number in joints:
            joint_index = joint_number - 1
            axis = ArmJointAxis(
                self.arm,
                joint_index,
                self.config.joint_gear_ratios,
                self.config.motor_direction_signs,
            )
            _LOGGER.info("Homing joint %d", joint_number)
            try:
                result = await home_joint(
                    axis,
                    lambda index=joint_index: self.home_sensors.is_active(index),
                    self.config.home_scan,
                    self.config.home_scan_directions[joint_index],
                    check_stop=self._ensure_motion_available,
                )
            except HomingError as error:
                raise HomingError(f"Joint {joint_number}: {error}") from error
            results.append({"joint": joint_number, **result})
        return {"joints": results}

    async def confirm_stored_calibration(self):
        async with self._motion_lock:
            self._ensure_motion_available()
            offsets = self.calibration.confirm_stored_calibration()
            return {
                "zero_offsets_degrees": offsets,
                "calibration": self.calibration.status(),
            }

    async def preview_cartesian(self, offset):
        self._validate_offset(offset)
        async with self._motion_lock:
            self._ensure_motion_available()
            offsets = self._require_calibration()
            motor_positions = await self.arm.read_positions()
            joint_degrees = self._joint_angles(motor_positions, offsets)
            joint_radians = tuple(math.radians(value) for value in joint_degrees)
            current_xyz = forward_kinematics_xyz(joint_radians)
            target_xyz = tuple(
                current_xyz[axis] + offset[axis] for axis in range(3)
            )
            return self._preview_cartesian_target(
                joint_radians,
                joint_degrees,
                motor_positions,
                offsets,
                target_xyz,
                enforce_joint_change_limit=False,
            )

    async def preview_approach(self, orientation):
        rotation = grasp_orientation(orientation)
        return await self._preview_tool_pose(
            (0.0, 0.0, 0.0),
            rotation,
            grasp_orientation=orientation,
        )

    async def preview_tool_pose(self, offset, direction, roll_degrees=0.0):
        rotation = tool_rotation_from_direction(direction, roll_degrees)
        normalized_direction = tuple(rotation[row][2] for row in range(3))
        return await self._preview_tool_pose(
            offset,
            rotation,
            tool_direction=normalized_direction,
            tool_roll_degrees=roll_degrees,
        )

    async def _preview_tool_pose(
        self,
        offset,
        rotation,
        *,
        grasp_orientation=None,
        tool_direction=None,
        tool_roll_degrees=None,
    ):
        self._validate_offset(offset)
        async with self._motion_lock:
            self._ensure_motion_available()
            offsets = self._require_calibration()
            motor_positions = await self.arm.read_positions()
            joint_degrees = self._joint_angles(motor_positions, offsets)
            joint_radians = tuple(math.radians(value) for value in joint_degrees)
            current_xyz = forward_kinematics_xyz(joint_radians)
            return self._preview_cartesian_target(
                joint_radians,
                joint_degrees,
                motor_positions,
                offsets,
                tuple(current_xyz[index] + offset[index] for index in range(3)),
                target_rotation=rotation,
                orientation=grasp_orientation,
                tool_direction=tool_direction,
                tool_roll_degrees=tool_roll_degrees,
                enforce_joint_change_limit=False,
            )

    async def jog_cartesian(self, axis, direction, step_mm):
        if axis not in ("x", "y", "z"):
            raise ValueError("Invalid Cartesian axis")
        if direction not in (-1, 1):
            raise ValueError("Direction must be 1 or -1")
        if (
            not isinstance(step_mm, int)
            or isinstance(step_mm, bool)
            or not self.config.cartesian_increment_min_mm
            <= step_mm
            <= self.config.cartesian_increment_max_mm
        ):
            raise ValueError("Cartesian step must be a whole number from 1 to 200 mm")

        async with self._motion_lock:
            self._ensure_motion_available()
            offsets = self._require_calibration()
            motor_positions = await self.arm.read_positions()
            current_joint_degrees = self._joint_angles(motor_positions, offsets)
            current_joint_radians = tuple(
                math.radians(value) for value in current_joint_degrees
            )
            current_xyz = forward_kinematics_xyz(current_joint_radians)
            target_xyz = list(current_xyz)
            target_xyz[("x", "y", "z").index(axis)] += direction * step_mm
            target_joint_radians, target_motor_positions, _ = (
                self._calculate_cartesian_target(
                    current_joint_radians,
                    tuple(target_xyz),
                    offsets,
                    enforce_joint_change_limit=True,
                )
            )
            speeds_user = tuple(
                self._cartesian_motor_speed(index, ratio)
                for index, ratio in enumerate(self.config.joint_gear_ratios)
            )
            await self._move_or_stop(
                self.arm.move_all_to(target_motor_positions, speeds_user)
            )
            return {
                "axis": axis,
                "direction": direction,
                "step_mm": step_mm,
                "target_xyz": tuple(target_xyz),
                "joint_degrees": tuple(
                    math.degrees(value) for value in target_joint_radians
                ),
            }

    async def move_approach(self, orientation):
        rotation = grasp_orientation(orientation)
        return await self._move_tool_pose(
            (0.0, 0.0, 0.0),
            rotation,
            grasp_orientation=orientation,
        )

    async def move_tool_pose(self, offset, direction, roll_degrees=0.0):
        rotation = tool_rotation_from_direction(direction, roll_degrees)
        normalized_direction = tuple(rotation[row][2] for row in range(3))
        return await self._move_tool_pose(
            offset,
            rotation,
            tool_direction=normalized_direction,
            tool_roll_degrees=roll_degrees,
        )

    async def _move_tool_pose(
        self,
        offset,
        rotation,
        *,
        grasp_orientation=None,
        tool_direction=None,
        tool_roll_degrees=None,
    ):
        self._validate_offset(offset)
        async with self._motion_lock:
            self._ensure_motion_available()
            offsets = self._require_calibration()
            motor_positions = await self.arm.read_positions()
            joint_degrees = self._joint_angles(motor_positions, offsets)
            joint_radians = tuple(math.radians(value) for value in joint_degrees)
            current_xyz = forward_kinematics_xyz(joint_radians)
            target_xyz = tuple(
                current_xyz[index] + offset[index] for index in range(3)
            )
            target_joint_radians, target_motor_positions, _ = (
                self._calculate_pose_target(
                    joint_radians,
                    target_xyz,
                    offsets,
                    rotation,
                    enforce_joint_change_limit=True,
                )
            )
            speeds_user = tuple(
                self._cartesian_motor_speed(index, ratio)
                for index, ratio in enumerate(self.config.joint_gear_ratios)
            )
            await self._move_or_stop(
                self.arm.move_all_to(target_motor_positions, speeds_user)
            )
            result = {
                "target_xyz": target_xyz,
                "joint_degrees": tuple(
                    math.degrees(value) for value in target_joint_radians
                ),
            }
            if grasp_orientation is not None:
                result["grasp_orientation"] = grasp_orientation
            if tool_direction is not None:
                result["tool_direction"] = tool_direction
            if tool_roll_degrees is not None:
                result["tool_roll_degrees"] = tool_roll_degrees
            return result

    async def move_manual(self, command):
        if command not in _MANUAL_MOVES:
            raise ValueError("Unknown manual motor command")
        async with self._motion_lock:
            self._ensure_motion_available()
            motor_positions = await self.arm.read_positions()
            target_positions = list(motor_positions)
            selected_motor_numbers = set()
            for motor_index, sign, setting_motor in _MANUAL_MOVES[command]:
                increment = self.settings.motor_increment(setting_motor)
                target_positions[motor_index] += sign * increment
                selected_motor_numbers.add(setting_motor)

            await self._move_or_stop(
                asyncio.gather(
                    *(
                        self.arm.move_motor_to(
                            motor_index,
                            target_positions[motor_index],
                            100000.0
                            * self.settings.motor_speed(setting_motor)
                            / 100.0,
                        )
                        for motor_index, _, setting_motor in _MANUAL_MOVES[command]
                    )
                )
            )
            return {
                "command": command,
                "target_positions": tuple(target_positions),
                "motor_numbers": tuple(sorted(selected_motor_numbers)),
            }

    async def test_joint_direction(self, joint_number):
        if type(joint_number) is not int or joint_number not in range(1, 7):
            raise ValueError("Joint number must be from 1 to 6")
        async with self._motion_lock:
            self._ensure_motion_available()
            positions = await self.arm.read_positions()
            joint_delta = [0.0] * 6
            joint_delta[joint_number - 1] = 1.0
            motor_deltas = motor_positions_for_joint_angles(
                joint_delta,
                gear_ratios=self.config.joint_gear_ratios,
                direction_signs=self.config.motor_direction_signs,
                zero_offsets_degrees=(0.0,) * 6,
            )
            active = tuple(
                (index, delta)
                for index, delta in enumerate(motor_deltas)
                if delta != 0.0
            )
            await self._move_or_stop(
                asyncio.gather(
                    *(
                        self.arm.move_motor_to(
                            index,
                            positions[index] + delta,
                            2.0 * self.config.joint_gear_ratios[index],
                        )
                        for index, delta in active
                    )
                )
            )
            return {
                "joint": joint_number,
                "step_degrees": 1.0,
                "motor_position_deltas": motor_deltas,
            }

    async def move_gripper(self, direction, additional_degrees=0.0):
        if direction not in (-1, 1):
            raise ValueError("Gripper direction must be 1 or -1")
        if (
            isinstance(additional_degrees, bool)
            or not isinstance(additional_degrees, (int, float))
            or not math.isfinite(additional_degrees)
            or not 0 <= additional_degrees <= 10
        ):
            raise ValueError("Additional gripper movement must be from 0 to 10 degrees")
        async with self._motion_lock:
            self._ensure_motion_available()
            increment = self.settings.motor_increment(7) + additional_degrees
            return await self.gripper.move_by(
                direction * increment,
                self.settings.motor_speed(7),
            )

    async def emergency_stop(self):
        self._stop_latched = True
        async with self._stop_lock:
            self._stop_latched = True
            results = await asyncio.gather(
                self.arm.emergency_stop(),
                self.gripper.emergency_stop(),
                return_exceptions=True,
            )
            failures = []
            for result in results:
                if isinstance(result, BaseException):
                    failures.append(str(result))
                elif isinstance(result, tuple):
                    failures.extend(result)
            if failures:
                raise SoftwareStopError(failures)
        return {"software_stop_latched": True, "hardware_estop_installed": False}

    async def reset_software_stop(self, operator_confirmed):
        if operator_confirmed is not True:
            raise ValueError("Explicit operator confirmation is required")
        async with self._stop_lock:
            await self.arm.reset_stop()
            await self.gripper.reset_stop()
            self._stop_latched = False
        return {"software_stop_latched": False}

    def _ensure_motion_available(self):
        if self._stop_latched:
            raise SoftwareStopLatchedError(
                "Software stop is latched; inspect the robot and explicitly reset it"
            )

    async def _move_or_stop(self, movement, expected_errors=()):
        try:
            return await movement
        except expected_errors:
            raise
        except Exception as movement_error:
            try:
                await self.emergency_stop()
            except Exception as stop_error:
                movement_error.add_note(
                    f"Emergency stop after the failed movement also failed: "
                    f"{stop_error}"
                )
            raise

    def _require_calibration(self):
        offsets = self.calibration.active_offsets_degrees
        if offsets is None:
            raise RobotNotReadyError(
                "Capture DH zero or confirm the saved calibration before Cartesian motion"
            )
        return offsets

    def _joint_angles(self, motor_positions, offsets):
        return joint_angles_from_motor_positions(
            motor_positions,
            gear_ratios=self.config.joint_gear_ratios,
            direction_signs=self.config.motor_direction_signs,
            zero_offsets_degrees=offsets,
        )

    def _cartesian_motor_speed(self, motor_index, gear_ratio):
        joint_speed = (
            self.config.cartesian_wrist_joint_speed_degrees_per_second
            if motor_index >= 3
            else self.config.cartesian_joint_speed_degrees_per_second
        )
        return (
            joint_speed
            * gear_ratio
            * self.settings.motor_speed(motor_index + 1)
            / 100.0
        )

    def _validate_saved_motor_position(self, record):
        if record.motor_direction_signs != self.config.motor_direction_signs:
            raise ValueError(
                "Saved motor position uses different motor direction signs"
            )
        if record.joint_gear_ratios != self.config.joint_gear_ratios:
            raise ValueError("Saved motor position uses different gear ratios")

    def _calculate_cartesian_target(
        self,
        current_joint_radians,
        target_xyz,
        offsets,
        *,
        enforce_joint_change_limit,
    ):
        target_joint_radians = inverse_kinematics_xyz(
            target_xyz,
            current_joint_radians,
            max_joint_change_degrees=self.config.max_joint_change_degrees,
            enforce_joint_change_limit=enforce_joint_change_limit,
        )
        return self._convert_joint_target(target_joint_radians, offsets)

    def _calculate_pose_target(
        self,
        current_joint_radians,
        target_xyz,
        offsets,
        target_rotation,
        *,
        enforce_joint_change_limit,
    ):
        target_joint_radians = inverse_kinematics_pose(
            target_xyz,
            target_rotation,
            current_joint_radians,
            max_joint_change_degrees=self.config.max_joint_change_degrees,
            enforce_joint_change_limit=enforce_joint_change_limit,
        )
        return self._convert_joint_target(target_joint_radians, offsets)

    def _convert_joint_target(self, target_joint_radians, offsets):
        target_degrees = tuple(
            math.degrees(value) for value in target_joint_radians
        )
        target_motor_positions = motor_positions_for_joint_angles(
            target_degrees,
            gear_ratios=self.config.joint_gear_ratios,
            direction_signs=self.config.motor_direction_signs,
            zero_offsets_degrees=offsets,
        )
        return (
            target_joint_radians,
            target_motor_positions,
            forward_kinematics_points(target_joint_radians),
        )

    def _preview_cartesian_target(
        self,
        current_joint_radians,
        current_joint_degrees,
        motor_positions,
        offsets,
        target_xyz,
        *,
        target_rotation=None,
        orientation=None,
        tool_direction=None,
        tool_roll_degrees=None,
        enforce_joint_change_limit,
    ):
        if target_rotation is None:
            target_joint_radians, target_motor_positions, predicted_points = (
                self._calculate_cartesian_target(
                    current_joint_radians,
                    target_xyz,
                    offsets,
                    enforce_joint_change_limit=enforce_joint_change_limit,
                )
            )
        else:
            target_joint_radians, target_motor_positions, predicted_points = (
                self._calculate_pose_target(
                    current_joint_radians,
                    target_xyz,
                    offsets,
                    target_rotation,
                    enforce_joint_change_limit=enforce_joint_change_limit,
                )
            )
        target_joint_degrees = tuple(
            math.degrees(value) for value in target_joint_radians
        )
        joint_delta_degrees = tuple(
            target - current
            for target, current in zip(target_joint_degrees, current_joint_degrees)
        )
        motor_rotation_changes = tuple(
            target - current
            for target, current in zip(target_motor_positions, motor_positions)
        )
        violations = [
            {
                "joint": index + 1,
                "delta_degrees": delta,
                "limit_degrees": self.config.max_joint_change_degrees,
            }
            for index, delta in enumerate(joint_delta_degrees)
            if abs(delta) > self.config.max_joint_change_degrees + 1e-9
        ]
        result = {
            "current_points": forward_kinematics_points(current_joint_radians),
            "predicted_points": predicted_points,
            "current_xyz": forward_kinematics_xyz(current_joint_radians),
            "current_joint_degrees": current_joint_degrees,
            "predicted_joint_degrees": target_joint_degrees,
            "target_xyz": target_xyz,
            "joint_delta_degrees": joint_delta_degrees,
            "motor_rotation_changes": motor_rotation_changes,
            "motor_direction_signs": self.config.motor_direction_signs,
            "joint_gear_ratios": self.config.joint_gear_ratios,
            "joint_limit_violations": violations,
        }
        if orientation is not None:
            result["grasp_orientation"] = orientation
        if tool_direction is not None:
            result["tool_direction"] = tool_direction
        if tool_roll_degrees is not None:
            result["tool_roll_degrees"] = tool_roll_degrees
        return result

    @staticmethod
    def _validate_offset(offset):
        if len(offset) != 3 or not all(math.isfinite(value) for value in offset):
            raise ValueError("XYZ offsets must contain three finite numbers")
