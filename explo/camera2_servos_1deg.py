"""Interactive test of two PCA9685 servos (camera 2), 1 degree per step.

Keys (type then Enter; repeat letters to move several steps, e.g. "dddd"):
  a / d : servo A  -1 / +1 deg
  w / s : servo B  +1 / -1 deg
  c     : center both servos
  q     : quit (releases servos)
"""

import argparse
import time

from adafruit_servokit import ServoKit

parser = argparse.ArgumentParser()
parser.add_argument("--ch-a", type=int, default=14, help="PCA9685 channel of servo A")
parser.add_argument("--ch-b", type=int, default=15, help="PCA9685 channel of servo B")
parser.add_argument("--start", type=float, default=90.0, help="start angle")
parser.add_argument("--min-us", type=int, default=1000)
parser.add_argument("--max-us", type=int, default=2000)
parser.add_argument("--delay", type=float, default=0.05, help="seconds between steps")
args = parser.parse_args()

kit = ServoKit(channels=16, address=0x40)
channels = {"a": args.ch_a, "b": args.ch_b}
angles = {"a": args.start, "b": args.start}

for key, ch in channels.items():
    servo = kit.servo[ch]
    servo.set_pulse_width_range(args.min_us, args.max_us)
    servo.actuation_range = 180
    servo.angle = angles[key]


def step(key, delta):
    target = max(0.0, min(180.0, angles[key] + delta))
    angles[key] = target
    kit.servo[channels[key]].angle = target
    time.sleep(args.delay)


moves = {"a": ("a", -1), "d": ("a", 1), "w": ("b", 1), "s": ("b", -1)}

try:
    while True:
        print(f"A(ch{args.ch_a})={angles['a']:.0f}  B(ch{args.ch_b})={angles['b']:.0f}")
        text = input("a/d w/s c q > ").strip().lower()
        for char in text:
            if char in moves:
                step(*moves[char])
            elif char == "c":
                for key in angles:
                    step(key, 90.0 - angles[key])
            elif char == "q":
                raise KeyboardInterrupt
except (KeyboardInterrupt, EOFError):
    pass
finally:
    for ch in channels.values():
        kit.servo[ch].angle = None
    kit._pca.deinit()
