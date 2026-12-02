"""Prompted, low-speed 5-degree wrist direction check for configured hardware."""

import asyncio

from robot_arm.config import RobotConfig
from robot_arm.hardware.mks_can import MksCanArm
from robot_arm.kinematics.motor_mapping import motor_positions_for_joint_angles


STEP_DEGREES = 45.0
JOINT_SPEED_DEGREES_PER_SECOND = 10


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

        for joint_number in (5, 6):
            current_positions = await arm.read_positions()
            motor_deltas = _motor_deltas(joint_number, config)
            print(
                f"J{joint_number} +{STEP_DEGREES:.1f} degrees maps to "
                f"M5 {motor_deltas[4]:+.1f} and M6 {motor_deltas[5]:+.1f} "
                "motor-shaft degrees."
            )
            if input(f"Type MOVE J{joint_number} to make this step: ") != (
                f"MOVE J{joint_number}"
            ):
                print("Cancelled; no further movement commanded.")
                return

            try:
                await asyncio.gather(
                    arm.move_motor_to(
                        4,
                        current_positions[4] + motor_deltas[4],
                        JOINT_SPEED_DEGREES_PER_SECOND
                        * config.joint_gear_ratios[4],
                    ),
                    arm.move_motor_to(
                        5,
                        current_positions[5] + motor_deltas[5],
                        JOINT_SPEED_DEGREES_PER_SECOND
                        * config.joint_gear_ratios[5],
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
                f"Observed encoder changes: M5 "
                f"{after_positions[4] - current_positions[4]:+.1f}, M6 "
                f"{after_positions[5] - current_positions[5]:+.1f} degrees."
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
