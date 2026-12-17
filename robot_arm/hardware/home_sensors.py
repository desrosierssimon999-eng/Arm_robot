"""Raspberry Pi GPIO reader for active-low KY-003 joint home sensors."""


class RpiGpioHomeSensors:
    def __init__(self, pins, gpio=None):
        if gpio is None:
            import RPi.GPIO as gpio

        self._gpio = gpio
        self._pins = tuple(pins)
        self._installed = tuple(pin for pin in self._pins if pin is not None)
        gpio.setmode(gpio.BCM)
        for pin in self._installed:
            gpio.setup(pin, gpio.IN, pull_up_down=gpio.PUD_UP)

    def has_sensor(self, joint_index):
        return self._pins[joint_index] is not None

    def is_active(self, joint_index):
        pin = self._pins[joint_index]
        if pin is None:
            raise ValueError(f"Joint {joint_index + 1} has no home sensor")
        return self._gpio.input(pin) == 0

    def close(self):
        if self._installed:
            self._gpio.cleanup(self._installed)
            self._installed = ()
