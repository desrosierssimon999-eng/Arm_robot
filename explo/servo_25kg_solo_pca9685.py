from adafruit_servokit import ServoKit
import time

# 16-channel PCA9685 board (address 0x40 by default)
kit = ServoKit(channels=16, address=0x40)
# Optional: set pulse range for your servo (common: 500–2500 µs)
int_n = 15
kit.servo[int_n].set_pulse_width_range(1000, 2000)
kit.servo[int_n].actuation_range = 180   # 0..180 degrees
# Move the servo
kit.servo[int_n].angle = 90
#kit.servo[int_n].angle = 90
#while True:
#    time.sleep(1)

kit._pca.deinit()