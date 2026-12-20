import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from jetauto_chassis_i2c.chassis_client import (  # noqa: E402
    MAX_ANGULAR_SPEED,
    MAX_LINEAR_SPEED,
    parse_drive,
    parse_velocity,
)


def test_velocity_parser_accepts_forward_strafe_and_rotation():
    assert parse_velocity('0.50 0 0') == [0.50, 0.0, 0.0]
    assert parse_velocity('0.10 0 0') == [0.10, 0.0, 0.0]
    assert parse_velocity('0 -0.10 0') == [0.0, -0.10, 0.0]
    assert parse_velocity('0 0 0.35') == [0.0, 0.0, 0.35]


@pytest.mark.parametrize(
    'line',
    [
        '0.10 0',
        '0.10 0 0 0',
        'not-a-number 0 0',
        '%f 0 0' % (MAX_LINEAR_SPEED + .01),
        '0 0 %f' % (MAX_ANGULAR_SPEED + .01),
    ])
def test_velocity_parser_rejects_bad_or_excessive_commands(line):
    with pytest.raises(ValueError):
        parse_velocity(line)


def test_drive_parser_accepts_forward_and_reverse_targets():
    assert parse_drive('drive 500') == [500, 500, 500, 500]
    assert parse_drive('drive -500') == [-500, -500, -500, -500]
    assert parse_drive('drive -10 20 -30 40') == [-10, 20, -30, 40]


@pytest.mark.parametrize(
    'line',
    ['drive', 'drive 0', 'drive 5001', 'drive -5001', 'drive 1 2 3', 'drive a'])
def test_drive_parser_rejects_bad_targets(line):
    with pytest.raises(ValueError):
        parse_drive(line)
