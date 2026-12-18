import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from jetauto_chassis_i2c.forward_drive import (  # noqa: E402
    FORWARD_ENCODER_SIGNS,
    RAW_ENCODER_TO_LOGICAL_MOTOR_IDS,
    forward_counts,
    normalize_drive_targets,
    normalize_forward_targets,
    wheel_speed_for_error,
)


def test_single_target_expands_to_all_four_wheels():
    assert normalize_forward_targets([500]) == [500, 500, 500, 500]


def test_four_targets_are_preserved():
    assert normalize_forward_targets([10, 20, 30, 40]) == [10, 20, 30, 40]


def test_signed_drive_targets_support_reverse():
    assert normalize_drive_targets([-500]) == [-500, -500, -500, -500]
    assert normalize_drive_targets([-10, 20, -30, 40]) == [-10, 20, -30, 40]


@pytest.mark.parametrize('values', [[], [1, 2], [0], [5001], [-1]])
def test_invalid_targets_are_rejected(values):
    with pytest.raises(ValueError):
        normalize_forward_targets(values)


@pytest.mark.parametrize('values', [[], [1, 2], [0], [5001], [-5001]])
def test_invalid_signed_drive_targets_are_rejected(values):
    with pytest.raises(ValueError):
        normalize_drive_targets(values)


def test_forward_counts_handle_per_wheel_encoder_sign():
    start = [100, 200, 300, 400]
    current = [600, -300, -200, 900]
    assert forward_counts(start, current) == [500, 500, 500, 500]
    assert FORWARD_ENCODER_SIGNS == (1, -1, -1, 1)


def test_raw_encoder_channels_map_back_to_the_same_physical_motors():
    # EncoderMotorController maps logical ids to physical (3, 4, 1, 2).
    logical_to_physical = {1: 3, 2: 4, 3: 1, 4: 2}
    selected_physical = [
        logical_to_physical[motor_id]
        for motor_id in RAW_ENCODER_TO_LOGICAL_MOTOR_IDS
    ]
    assert selected_physical == [1, 2, 3, 4]


def test_speed_controller_reverses_for_overshoot_and_has_minimum_step():
    assert wheel_speed_for_error(500, .08, 12) == 12
    assert wheel_speed_for_error(3, .08, 12) == 1
    assert wheel_speed_for_error(-3, .08, 12) == -1
    assert wheel_speed_for_error(0, .08, 12) == 0
