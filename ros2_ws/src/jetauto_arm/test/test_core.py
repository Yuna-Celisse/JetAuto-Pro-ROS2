import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from jetauto_arm.planner import (  # noqa: E402
    endpoint_errors, format_errors, gripper_contact_detected, move_duration,
    trajectory,
)
from jetauto_arm.uart_driver import (  # noqa: E402
    load_packet, move_packet, voltage_limit_packet,
)


def test_move_packet_matches_verified_uart_format():
    packet = move_packet(1, 650, 1000)
    assert packet == bytes.fromhex('55550107018a02e8037f')
    servo_id, function, command, position, duration = struct.unpack(
        '<BBBHH', packet[2:9])
    assert (servo_id, function, command, position, duration) == (1, 7, 1, 650, 1000)
    assert sum(packet[2:]) % 256 == 255


def test_load_packet_enables_torque_before_move():
    assert load_packet(7, True) == bytes.fromhex('555507041f01d4')
    assert sum(load_packet(7, True)[2:]) % 256 == 255


def test_voltage_limit_packet_encodes_millivolts():
    packet = voltage_limit_packet(7, 4500, 14000)
    assert packet[:2] == b'\x55\x55'
    assert packet[2:9] == struct.pack('<BBBHH', 7, 7, 22, 4500, 14000)
    assert sum(packet[2:]) % 256 == 255


def test_pulse_speed_and_minimum_cycles():
    assert move_duration(300, 200, 200) == 1500
    assert move_duration(3, 200, 115) == 115
    assert move_duration(-300, 150, 200) == 2000


def test_factory_ready_is_one_direct_frame():
    limits = [(0, 700)] + [(0, 1000)] * 5
    cfg = {
        'name': 'factory_ready',
        'speed': 200,
        'points': {},
        'factory': [[1000, 500, 215, 15, 700, 500, 500]],
    }
    frames = trajectory(cfg, [608, 208, 15, 694, 867, 500], limits)
    assert frames == [[1835, 500, 215, 15, 700, 500, 500]]


def test_pick_uses_original_factory_frames_from_current_pose():
    limits = [(0, 700)] + [(0, 1000)] * 5
    factory = [
        [500, 200, 215, 15, 650, 875, 500],
        [1500, 200, 257, 292, 231, 875, 500],
        [200, 200, 257, 292, 231, 875, 500],
        [500, 500, 257, 292, 231, 875, 500],
        [200, 500, 257, 292, 231, 875, 500],
        [1500, 560, 215, 15, 650, 875, 500],
    ]
    cfg = {
        'name': 'pick',
        'speed': 150,
        'points': {},
        'factory': factory,
    }
    start = [508, 208, 15, 696, 868, 500]

    frames = trajectory(cfg, start, limits)

    first_goal = factory[0][1:]
    first_gap = max(abs(a - b) for a, b in zip(start, first_goal))
    assert frames[0] == [
        (first_gap * 1000 + 149) // 150,
        *first_goal,
    ]
    assert [row[1:] for row in frames] == [row[1:] for row in factory]
    assert frames[2][0] == 200
    assert frames[4][0] == 200
    assert frames[-1][0] == (
        max(abs(a - b) for a, b in zip(factory[4][1:], factory[5][1:]))
        * 1000 + 149
    ) // 150


def test_pick_resumes_lift_when_object_blocks_gripper_at_low_pose():
    limits = [(0, 700)] + [(0, 1000)] * 5
    factory = [
        [500, 200, 215, 15, 650, 875, 500],
        [1500, 200, 257, 292, 231, 875, 500],
        [200, 200, 257, 292, 231, 875, 500],
        [500, 500, 257, 292, 231, 875, 500],
        [200, 500, 257, 292, 231, 875, 500],
        [1500, 560, 215, 15, 650, 875, 500],
    ]
    cfg = {
        'name': 'pick',
        'speed': 150,
        'points': {},
        'factory': factory,
    }
    start = [395, 254, 288, 230, 872, 499]

    frames = trajectory(cfg, start, limits)

    assert len(frames) == 1
    assert frames[0][1] == 395
    assert frames[0][2:] == [215, 15, 650, 875, 500]
    gap = max(abs(a - b) for a, b in zip(start, frames[0][1:]))
    assert frames[0][0] == (gap * 1000 + 149) // 150


def test_gripper_contact_ignores_only_id1_endpoint_error_not_limits():
    limits = [(0, 700)] + [(0, 1000)] * 5
    goal = [500, 257, 292, 231, 875, 500]
    positions = [395, 254, 288, 230, 872, 499]

    assert endpoint_errors(goal, positions, limits, 30) == [(1, 'endpoint')]
    assert endpoint_errors(
        goal, positions, limits, 30, ignore_servo_ids=(1,)) == []
    assert endpoint_errors(
        goal, [801, 254, 288, 230, 872, 499],
        limits, 30, ignore_servo_ids=(1,)) == [(1, 'limit')]


def test_gripper_contact_detection_adapts_to_object_size():
    assert gripper_contact_detected(500, 221, 225)
    assert gripper_contact_detected(500, 221, 395)
    assert gripper_contact_detected(500, 221, 498)
    assert not gripper_contact_detected(500, 221, 221)
    assert not gripper_contact_detected(500, 221, 500)


def test_endpoint_errors_keep_axis_reasons():
    errors = endpoint_errors(
        [500, 215, 15, 700, 875, 500],
        [500, 219, 15, 704, 875, 500],
        [(0, 700)] + [(0, 1000)] * 5,
    )
    assert errors == [(2, 'endpoint'), (4, 'endpoint')]
    assert format_errors(errors) == '2:endpoint 4:endpoint'


def test_factory_pick_tolerance_allows_servo_stop_and_deadband():
    limits = [(0, 700)] + [(0, 1000)] * 5
    goal = [200, 215, 15, 650, 875, 500]
    positions = [221, 209, 15, 651, 868, 500]

    assert endpoint_errors(goal, positions, limits) == [
        (1, 'endpoint'), (2, 'endpoint'), (5, 'endpoint')]
    assert endpoint_errors(goal, positions, limits, 30) == []
