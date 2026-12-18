import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from jetauto_chassis_i2c.mecanum import MecanumChassis  # noqa: E402


class DummyMotor:
    def __init__(self):
        self.commands = []

    def set_speed(self, values):
        self.commands.append(list(values))


def test_forward_and_stop_mapping():
    motor = DummyMotor()
    chassis = MecanumChassis(motor_controller=motor)
    values = chassis.set_velocity(300, __import__('math').pi / 2, 0, fake=True)
    assert len(values) == 4
    assert values[0] == values[1] == values[2] == values[3]
    chassis.set_velocity(300, __import__('math').pi / 2, 0)
    assert motor.commands[-1] == values
    chassis.reset_motors()
    assert motor.commands[-1] == [0, 0, 0, 0]


def test_rotation_directions_are_opposed():
    chassis = MecanumChassis(motor_controller=DummyMotor())
    values = chassis.wheel_speeds(0, 0, .2)
    assert values[0] < 0 and values[2] < 0
    assert values[1] > 0 and values[3] > 0
