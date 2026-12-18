"""Port of the legacy jetauto_sdk.mecanum driver used by the I2C chassis."""

import math
import time

from .encoder_motor import EncoderMotorController


class MecanumChassis:
    def __init__(self, a=103, b=97, wheel_diameter=96.5,
                 pulse_per_cycle=44 * 178, motor_controller=None):
        self.motor_controller = motor_controller or EncoderMotorController(1)
        self.a = float(a)
        self.b = float(b)
        self.wheel_diameter = float(wheel_diameter)
        self.pulse_per_cycle = float(pulse_per_cycle)

    def speed_covert(self, speed):
        return (speed / (math.pi * self.wheel_diameter)
                * self.pulse_per_cycle * 0.01)

    def reset_motors(self):
        self.motor_controller.set_speed((0, 0, 0, 0))

    def wheel_speeds(self, speed, direction, angular_rate):
        vx = speed * math.sin(direction)
        vy = speed * math.cos(direction)
        vp = angular_rate * (self.a + self.b)
        v1 = vy - vx - vp
        v2 = vy + vx + vp
        v3 = vy - vx + vp
        v4 = vy + vx - vp
        return [int(self.speed_covert(v)) for v in (-v2, v3, v1, -v4)]

    def set_velocity(self, speed, direction, angular_rate,
                     speed_up=False, fake=False):
        values = self.wheel_speeds(speed, direction, angular_rate)
        if fake:
            return values
        if speed_up:
            self.motor_controller.set_speed(values[:-1])
            time.sleep(.03)
        self.motor_controller.set_speed(values)
        return values
