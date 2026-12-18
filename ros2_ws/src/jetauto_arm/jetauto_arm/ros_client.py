"""SSH-friendly client used by the existing 3D Windows host.

It preserves the line protocol expected by Arm/Panel.ps1 while all hardware
access is performed by the persistent `/arm/arm_node` ROS 2 node.
"""

import base64
import json
import os
import select
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from jetauto_arm_interfaces.action import ExecuteTrajectory
from jetauto_arm_interfaces.msg import ArmFrame
from jetauto_arm_interfaces.srv import GetArmState, JogArm

from .planner import FACTORY_PICK_TOLERANCE, SERVO_IDS, distance, trajectory


class RosUnavailable(RuntimeError):
    pass


class ArmClient(Node):
    def __init__(self):
        super().__init__('jetauto_arm_client', namespace='arm')
        self.state_client = self.create_client(GetArmState, 'get_state')
        self.jog_client = self.create_client(JogArm, 'jog')
        self.action_client = ActionClient(
            self, ExecuteTrajectory, 'execute_trajectory')

    def wait_services(self, timeout=10.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.state_client.service_is_ready() and self.jog_client.service_is_ready():
                return True
            rclpy.spin_once(self, timeout_sec=.05)
        return False

    def call_state(self, timeout=5.0):
        future = self.state_client.call_async(GetArmState.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError('GetArmState timed out')
        response = future.result()
        if not response.success:
            raise RuntimeError(response.message)
        return response.state

    def call_jog(self, servo_id, delta, speed, minimum_ms, tolerance, timeout=35.0):
        request = JogArm.Request()
        request.servo_id = int(servo_id)
        request.delta = int(delta)
        request.speed_pps = int(speed)
        request.min_duration_ms = int(minimum_ms)
        request.tolerance = int(tolerance)
        future = self.jog_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done() or future.result() is None:
            raise RuntimeError('JogArm timed out')
        return future.result()

    def wait_action_server(self, timeout=8.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.action_client.server_is_ready():
                return True
            rclpy.spin_once(self, timeout_sec=.05)
        return False


def state_arrays(state):
    ids = [int(value) for value in state.servo_ids]
    positions = [int(value) for value in state.positions]
    lower = [int(value) for value in state.lower_limits]
    upper = [int(value) for value in state.upper_limits]
    return ids, positions, list(zip(lower, upper))


def print_limits(state):
    ids, _, limits = state_arrays(state)
    for servo_id, (low, high) in zip(ids, limits):
        print('LIMIT %d %d %d' % (servo_id, low, high))


def print_footer(state):
    ids, positions, _ = state_arrays(state)
    print('UART  /  ROS 2  /  jetauto_arm_node')
    print('ID        ' + ' '.join('%3d' % value for value in ids))
    print('READBACK ' + ' '.join(str(value) for value in positions), flush=True)


def decode_cfg(encoded):
    return json.loads(base64.b64decode(encoded).decode('utf-8'))


def encode_plan(cfg):
    raw = json.dumps(cfg, separators=(',', ':')).encode('utf-8')
    return base64.b64encode(raw).decode('ascii')


def mode_state(client):
    state = client.call_state()
    print_limits(state)
    print_footer(state)
    return 0


def mode_preview(client, encoded):
    state = client.call_state()
    _, positions, limits = state_arrays(state)
    print_limits(state)
    cfg = decode_cfg(encoded)
    try:
        cfg['start'] = positions
        cfg['frames'] = trajectory(cfg, positions, limits)
        print('PLAN ' + encode_plan(cfg))
        print('ms  /  ID 1  2  3  4  5  7')
        for row in cfg['frames']:
            print('TARGET ' + ' '.join(str(value) for value in row))
    except ValueError as exc:
        print('LOCK ' + str(exc))
    print_footer(state)
    return 0


def mode_jog(client, arguments):
    servo_id, delta, deadline = [int(value) for value in arguments[:3]]
    expected = [int(value) for value in arguments[3:9]]
    speed = int(os.environ.get('JETAUTO_SPEED', '150'))
    state = client.call_state()
    ids, positions, _ = state_arrays(state)
    print_limits(state)
    if not 0 <= deadline - time.time() <= 12:
        print('REJECT Expired')
        print_footer(state)
        return 1
    if len(expected) != len(positions) or distance(expected, positions) > 3:
        print('REJECT Pose changed')
        print_footer(state)
        return 1
    print('BEFORE ' + ' '.join(str(value) for value in positions), flush=True)
    response = client.call_jog(
        servo_id, delta, speed, minimum_ms=200, tolerance=3)
    if not response.accepted:
        print('REJECT ' + response.message)
        print_footer(response.state)
        return 1
    print('SENT ID %d target %d' % (servo_id, int(response.target)))
    print('ERROR_PULSES %d' % int(response.tracking_error))
    print_footer(response.state)
    return 0


def feedback_lines(message):
    message = getattr(message, 'feedback', message)
    phase = message.phase
    target = [int(value) for value in message.target_positions]
    actual = [int(value) for value in message.actual_positions]
    if phase == 'dispatched':
        print('BEFORE ' + ' '.join(str(value) for value in actual), flush=True)
        print('FRAME %d TARGET %s' % (
            int(message.current_frame),
            ' '.join(str(value) for value in target)), flush=True)
    elif phase in ('live', 'actual', 'recheck'):
        print('%s %s' % (
            phase.upper(), ' '.join(str(value) for value in actual)), flush=True)
        if phase != 'live':
            errors = [
                int(actual[index] - target[index])
                for index in range(len(target))]
            print(
                'ERROR_BY_ID ' + ' '.join(str(value) for value in errors),
                flush=True)
    elif phase == 'fault':
        print('READBACK ' + ' '.join(str(value) for value in actual), flush=True)


def mode_execute(client, encoded, interactive=True):
    state = client.call_state()
    ids, positions, limits = state_arrays(state)
    print_limits(state)
    cfg = decode_cfg(encoded)
    try:
        expected = [int(value) for value in cfg['start']]
        if len(expected) != len(positions) or distance(expected, positions) > 3:
            raise ValueError('Start changed')
        tolerance = int(cfg.get(
            'tolerance',
            FACTORY_PICK_TOLERANCE
            if cfg.get('name') == 'pick' else 3))
        if not 0 <= tolerance <= 50:
            raise ValueError('tolerance must be 0..50')
        allow_gripper_contact = bool(cfg.get(
            'allow_gripper_contact', cfg.get('name') == 'pick'))
        remaining = float(cfg['expires']) - time.time()
        if not 0 <= remaining <= 15:
            raise ValueError('Expired')
        planned = trajectory(cfg, expected, limits)
        if planned != cfg['frames']:
            raise ValueError('Preview mismatch')
    except (KeyError, TypeError, ValueError) as exc:
        print('REJECT ' + str(exc))
        print_footer(state)
        return 1
    if not client.wait_action_server():
        raise RuntimeError('ExecuteTrajectory action server unavailable')

    goal = ExecuteTrajectory.Goal()
    goal.tolerance = tolerance
    goal.allow_gripper_contact = allow_gripper_contact
    print('TOLERANCE %d' % tolerance, flush=True)
    print(
        'GRIPPER_CONTACT ' + ('allow' if allow_gripper_contact else 'strict'),
        flush=True,
    )
    for row in cfg['frames']:
        frame = ArmFrame()
        frame.duration_ms = int(row[0])
        frame.positions = [int(value) for value in row[1:]]
        goal.frames.append(frame)

    goal_future = client.action_client.send_goal_async(
        goal, feedback_callback=feedback_lines)
    rclpy.spin_until_future_complete(client, goal_future, timeout_sec=5.0)
    if not goal_future.done() or goal_future.result() is None:
        raise RuntimeError('Goal submission timed out')
    goal_handle = goal_future.result()
    if not goal_handle.accepted:
        print('REJECT Goal rejected')
        print_footer(state)
        return 1

    result_future = goal_handle.get_result_async()
    cancel_sent = False
    while rclpy.ok() and not result_future.done():
        if interactive and not cancel_sent and select.select([sys.stdin], [], [], 0)[0]:
            if sys.stdin.readline() == '':
                goal_handle.cancel_goal_async()
                cancel_sent = True
        rclpy.spin_once(client, timeout_sec=.04)
    if not result_future.done():
        raise RuntimeError('Action result timed out')
    wrapped = result_future.result()
    result = wrapped.result
    if result.message:
        print(result.message, flush=True)
    final = [int(value) for value in result.final_positions]
    if len(final) == len(ids):
        state.positions = final
        print_footer(state)
    else:
        try:
            print_footer(client.call_state())
        except Exception:
            pass
    return 0 if result.success else 1


def mode_pad(client, arguments):
    servo_id = int(arguments[0])
    stride = int(arguments[1])
    once = int(arguments[2])
    speed = int(os.environ.get('JETAUTO_SPEED', '150'))
    state = client.call_state()
    ids, positions, limits = state_arrays(state)
    if servo_id not in ids:
        raise RuntimeError('Unknown servo ID')
    index = ids.index(servo_id)
    low, high = limits[index]
    x = positions[index]
    print('INITIAL ' + ' '.join(str(value) for value in positions), flush=True)
    previous = 0
    last = time.monotonic()
    sequence = 0
    final_state = state
    try:
        while time.monotonic() - last < .060:
            sequence += 1
            issued = time.monotonic()
            print('PAD %d %d %d %d' % (sequence, x, low, high), flush=True)
            if not select.select([sys.stdin], [], [], 2.0)[0]:
                return 0
            line = sys.stdin.readline()
            if line == '':
                return 0
            try:
                reply_sequence, direction = [int(value) for value in line.split()]
            except ValueError:
                raise RuntimeError('Invalid pad reply')
            if reply_sequence != sequence or direction not in (-1, 0, 1):
                raise RuntimeError('Invalid pad reply')
            if once and previous and direction:
                raise RuntimeError('Release key first')
            if direction and time.monotonic() - issued > .32:
                raise RuntimeError('Stale key; check network')
            if direction:
                if time.monotonic() - issued > .32:
                    raise RuntimeError('Key expired')
                last = time.monotonic()
                target = x + stride * direction
                if low <= target <= high:
                    response = client.call_jog(
                        servo_id, stride * direction, speed,
                        minimum_ms=115, tolerance=10)
                    if not response.accepted:
                        raise RuntimeError(response.message)
                    final_state = response.state
                    x = int(response.state.positions[index])
                    if not low <= x <= high or abs(x - int(response.target)) > 10:
                        print('Tracking error id=%d target=%d actual=%d' % (
                            servo_id, int(response.target), x), flush=True)
                        print_footer(response.state)
                        return 1
            previous = direction
            time.sleep(max(0, .105 - (time.monotonic() - issued)))
        return 0
    finally:
        try:
            final_state = client.call_state()
            print_footer(final_state)
        except Exception:
            pass


def main(argv=None):
    arguments = list(sys.argv[1:] if argv is None else argv)
    if not arguments:
        print('Usage: arm_client state|preview|jog|execute|pad ...', file=sys.stderr)
        return 2
    rclpy.init(args=[])
    client = ArmClient()
    try:
        if not client.wait_services():
            print('ROS_UNAVAILABLE', flush=True)
            return 86
        mode = arguments[0]
        if mode == 'state':
            return mode_state(client)
        if mode == 'preview':
            return mode_preview(client, arguments[1])
        if mode == 'jog':
            return mode_jog(client, arguments[1:])
        if mode == 'execute':
            return mode_execute(
                client, arguments[1],
                interactive=('--no-cancel' not in arguments[2:]))
        if mode == 'pad':
            return mode_pad(client, arguments[1:4])
        raise ValueError('Unknown mode: ' + mode)
    except RosUnavailable:
        print('ROS_UNAVAILABLE', flush=True)
        return 86
    except Exception as exc:
        print('ERROR ' + str(exc), flush=True)
        return 1
    finally:
        client.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
