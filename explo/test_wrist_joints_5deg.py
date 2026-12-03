"""Prompted, low-speed 5-degree wrist direction check for configured hardware."""

import asyncio
from pathlib import Path
import sys

parent_dir = str(Path(__file__).resolve().parent.parent)
sys.path.append(parent_dir)

from robot_arm.config import RobotConfig
from robot_arm.hardware.mks_can import MksCanArm
from robot_arm.kinematics.motor_mapping import motor_positions_for_joint_angles


STEP_DEGREES = 45.0
JOINT_SPEED_DEGREES_PER_SECOND = 1000
JOINT_LIST = [5,6]

def _motor_deltas(joint_number, config):
    joint_delta = [0.0] * 6
    joint_delta[joint_number - 1] = STEP_DEGREES
    return motor_positions_for_joint_angles(
        joint_delta,
        gear_ratios=config.joint_gear_ratios,
        direction_signs=config.motor_direction_signs,
        zero_offsets_degrees=(0.0,) * 6,
    )


async def main():
    config = RobotConfig.from_env()
    if config.mode != "hardware":
        raise RuntimeError("Set ROBOT_MODE=hardware to use this diagnostic")

    print(
        "WARNING: This commands physical wrist motors. Keep the arm clear, "
        "stay at the controls, and stop if motion is unexpected."
    )

    arm = MksCanArm(config)
    initialized = False
    try:
        await arm.initialize()
        initialized = True

        for joint_number in JOINT_LIST:
            motor_index = joint_number - 1
            motor_id = motor_index + 1
            current_positions = await arm.read_positions()
            motor_deltas = _motor_deltas(joint_number, config)
            print(
                f"J{joint_number} +{STEP_DEGREES:.1f} degrees maps to "
                f"M{motor_id} {motor_deltas[motor_index]:+.1f} motor-shaft degrees."
            )
            if input(f"Type MOVE J{joint_number} to make this step: ") != (
                f"MOVE J{joint_number}"
            ):
                print("Cancelled; no further movement commanded.")
                return

            try:
                await asyncio.gather(
                    arm.move_motor_to(
                        motor_index,
                        current_positions[motor_index] + motor_deltas[motor_index],
                        JOINT_SPEED_DEGREES_PER_SECOND
                        * config.joint_gear_ratios[motor_index],
                    ),
                )
            except BaseException as movement_error:
                try:
                    stop_failures = await arm.emergency_stop()
                    if stop_failures:
                        movement_error.add_note(
                            "Emergency stop reported: " + "; ".join(stop_failures)
                        )
                except Exception as stop_error:
                    movement_error.add_note(
                        f"Emergency stop after the failed move also failed: "
                        f"{stop_error}"
                    )
                raise

            after_positions = await arm.read_positions()
            print(
                f"Observed encoder change: M{motor_id} "
                f"{after_positions[motor_index] - current_positions[motor_index]:+.1f} degrees."
            )
            if joint_number == 5:
                print(
                    "Inspect the wrist before continuing. The J6 step is "
                    "separate and requires its own confirmation."
                )
    finally:
        if initialized:
            await arm.close()


if __name__ == "__main__":
    asyncio.run(main())
