"""Move CAN motor 6 to an absolute position of 25 degrees."""

import asyncio
import os
import time

async def main():
    from mks_servo_can import Axis, CANInterface, RotaryKinematics, const

    channel = os.getenv("CAN_CHANNEL", "can0")
    bitrate = int(os.getenv("CAN_BITRATE", "500000"))

    interface = CANInterface(
        use_simulator=False,
        interface_type="socketcan",
        channel=channel,
        bitrate=bitrate,
    )

    await interface.connect()
    try:
        kinematics = RotaryKinematics(
            steps_per_revolution=const.ENCODER_PULSES_PER_REVOLUTION
        )
        axis = Axis(
            interface,
            motor_can_id=6,
            name="MKS_Motor_6",
            kinematics=kinematics,
        )

        await axis.initialize(calibrate=False, home=False)
        await axis.enable_motor()
        for i in range (0, 21):

            await axis.move_to_position_abs_user(
                i * 100,
                speed_user=10000.0,
                wait=True,
            )

            print("Moteur 6 envoyé à  " + str(i) + " degrés.")

            time.sleep(1)
    finally:
        if interface.is_connected:
            await interface.disconnect()


if __name__ == "__main__":
    asyncio.run(main())
