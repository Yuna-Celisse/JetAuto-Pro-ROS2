"""Helpers for encoder-closed-loop forward movement."""

import math


# read_encoder() returns the four physical board registers in register order.
# EncoderMotorController.set_speed(..., motor_id=...) expects the legacy logical
# wheel id, so these are the logical ids that select physical motors 1, 2, 3, 4.
RAW_ENCODER_TO_LOGICAL_MOTOR_IDS = (3, 4, 1, 2)

# Raw encoder delta produced by a positive forward wheel command.
FORWARD_ENCODER_SIGNS = (1, -1, -1, 1)

MAX_FORWARD_COUNTS = 5000


def normalize_forward_targets(values, maximum=MAX_FORWARD_COUNTS):
    """Return four positive targets from ``[n]`` or ``[n1, n2, n3, n4]``."""
    values = list(values)
    if len(values) == 1:
        values *= 4
    elif len(values) != 4:
        raise ValueError('expected one target or four per-wheel targets')

    if any(isinstance(value, bool) or not isinstance(value, int)
           for value in values):
        raise ValueError('targets must be integers')
    if any(value < 1 or value > int(maximum) for value in values):
        raise ValueError(
            'forward targets must be in 1..%d encoder counts' % int(maximum))
    return values


def normalize_drive_targets(values, maximum=MAX_FORWARD_COUNTS):
    """Return four signed, non-zero targets for straight forward/backward drive."""
    values = list(values)
    if len(values) == 1:
        values *= 4
    elif len(values) != 4:
        raise ValueError('expected one target or four per-wheel targets')

    if any(isinstance(value, bool) or not isinstance(value, int)
           for value in values):
        raise ValueError('targets must be integers')
    if any(value == 0 or abs(value) > int(maximum) for value in values):
        raise ValueError(
            'drive targets must be non-zero and within -%d..%d encoder counts'
            % (int(maximum), int(maximum)))
    return values


def forward_counts(start, current):
    """Convert raw cumulative encoders to forward counts for each wheel."""
    if len(start) != 4 or len(current) != 4:
        raise ValueError('expected four encoder channels')
    return [
        int(current[index] - start[index]) * FORWARD_ENCODER_SIGNS[index]
        for index in range(4)
    ]


def wheel_speed_for_error(error, proportional_gain, maximum_speed):
    """Return a signed integer speed with at least one unit outside deadband."""
    if error == 0:
        return 0
    magnitude = int(math.ceil(abs(error) * float(proportional_gain)))
    magnitude = max(1, min(int(maximum_speed), magnitude))
    return magnitude if error > 0 else -magnitude
