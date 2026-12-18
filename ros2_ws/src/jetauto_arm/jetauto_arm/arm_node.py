"""ROS 2 wrapper around the verified JetAuto Pro six-servo UART driver."""

import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from jetauto_arm_interfaces.action import ExecuteTrajectory
from jetauto_arm_interfaces.msg import ArmState
from jetauto_arm_interfaces.srv import GetArmState, JogArm, MoveArm

from .planner import (
    SERVO_IDS, endpoint_errors, format_errors, gripper_contact_detected,
    move_duration,
)
from .uart_driver import ArmDriverError, ArmUart, MockArm


class ArmNode(Node):
    def __init__(self):
        super().__init__('arm_node')
        defaults = {
            'servo_ids': list(SERVO_IDS),
            'soft_limits': [0, 700, 0, 1000, 0, 1000, 0, 1000, 0, 1000, 0, 1000],
            'port': '/dev/ttyTHS1',
            'baudrate': 115200,
            'state_rate_hz': 1.0,
            'settle_ms': 250,
            'cancel_grace_ms': 80,
            'tracking_tolerance': 3,
            'live_feedback_hz': 10.0,
            'manage_getty': False,
            'mock': False,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        ids = tuple(int(value) for value in self.get_parameter('servo_ids').value)
        flat = list(self.get_parameter('soft_limits').value)
        if len(flat) != 12:
            raise ValueError('soft_limits must contain six inclusive bounds')
        self.soft_limits = [(int(flat[n]), int(flat[n + 1])) for n in range(0, 12, 2)]
        self.settle_seconds = max(0, int(self.get_parameter('settle_ms').value)) / 1000.0
        self.cancel_grace_seconds = max(
            0, int(self.get_parameter('cancel_grace_ms').value)) / 1000.0
        self.default_tolerance = int(self.get_parameter('tracking_tolerance').value)
        live_hz = max(0.0, float(self.get_parameter('live_feedback_hz').value))
        self.live_feedback_period = 1.0 / live_hz if live_hz > 0 else 0.0

        if self.get_parameter('mock').value:
            self.driver = MockArm(ids=ids, soft_limits=self.soft_limits)
        else:
            self.driver = ArmUart(
                port=str(self.get_parameter('port').value),
                baudrate=int(self.get_parameter('baudrate').value),
                ids=ids,
                soft_limits=self.soft_limits,
                manage_getty=bool(self.get_parameter('manage_getty').value),
            )
        self.ids = tuple(self.driver.ids)
        self._driver_lock = threading.RLock()
        self._operation_lock = threading.Lock()
        self._cache_lock = threading.Lock()
        self._last_positions = None
        self._last_error = ''
        self._group = ReentrantCallbackGroup()
        self._state_pub = self.create_publisher(ArmState, 'state', 10)

        self.driver.open()
        with self._driver_lock:
            self._last_positions = self.driver.read_positions()
        try:
            load_states = self.driver.read_load_states()
            self.get_logger().info(
                'Servo load states: ' + ' '.join(
                    '%d=%d' % (servo_id, load_states[servo_id])
                    for servo_id in self.ids))
            changes = self.driver.ensure_voltage_limits(14000)
            for servo_id, old_high, new_high in changes:
                self.get_logger().info(
                    'Raised servo %d voltage limit: %d -> %d mV' % (
                        servo_id, old_high, new_high))
        except Exception as exc:
            self.get_logger().warning(
                'Cannot read servo load states: %s' % exc)
        self._publish_positions(self._last_positions)

        self.create_service(
            GetArmState, 'get_state', self._get_state_callback,
            callback_group=self._group)
        self.create_service(
            MoveArm, 'move', self._move_callback,
            callback_group=self._group)
        self.create_service(
            JogArm, 'jog', self._jog_callback,
            callback_group=self._group)
        self._action = ActionServer(
            self,
            ExecuteTrajectory,
            'execute_trajectory',
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._group,
        )
        rate = float(self.get_parameter('state_rate_hz').value)
        self._timer = self.create_timer(
            1.0 / rate if rate > 0 else 3600.0,
            self._publish_cached_state,
            callback_group=self._group,
        ) if rate > 0 else None
        self.get_logger().info(
            'Arm driver ready: ids=%s, port=%s, mock=%s' % (
                list(self.ids),
                self.get_parameter('port').value,
                bool(self.get_parameter('mock').value),
            ))

    def _state_message(self, positions, online=True, status='online'):
        state = ArmState()
        state.stamp = self.get_clock().now().to_msg()
        state.online = bool(online)
        state.servo_ids = [int(value) for value in self.ids]
        state.positions = [int(value) for value in positions]
        state.lower_limits = [int(low) for low, _ in self.driver.limits]
        state.upper_limits = [int(high) for _, high in self.driver.limits]
        state.status = str(status)
        return state

    def _publish_positions(self, positions, status='online'):
        state = self._state_message(positions, True, status)
        self._state_pub.publish(state)
        return state

    def _offline_state(self, message):
        positions = self._last_positions or [0] * len(self.ids)
        return self._state_message(positions, False, message)

    def _update_cache(self, positions):
        with self._cache_lock:
            self._last_positions = list(positions)
            self._last_error = ''

    def _cached_state(self):
        with self._cache_lock:
            positions = list(self._last_positions or [0] * len(self.ids))
            return self._state_message(positions, False, self._last_error or 'unavailable')

    def _read(self):
        with self._driver_lock:
            return self.driver.read_positions()

    def _get_state_callback(self, request, response):
        del request
        try:
            positions = self._read()
            self._update_cache(positions)
            response.success = True
            response.message = 'OK'
            response.state = self._publish_positions(positions)
        except Exception as exc:
            response.success = False
            response.message = str(exc)
            response.state = self._offline_state(str(exc))
        return response

    def _publish_cached_state(self):
        if self._operation_lock.locked():
            return
        if not self._driver_lock.acquire(blocking=False):
            return
        try:
            positions = self.driver.read_positions()
            with self._driver_lock:
                self._update_cache(positions)
                self._publish_positions(positions)
        except Exception as exc:
            with self._cache_lock:
                self._last_error = str(exc)
            self._publish_positions(self._last_positions or [0] * len(self.ids), str(exc))
        finally:
            self._driver_lock.release()

    def _begin_operation(self):
        return self._operation_lock.acquire(blocking=False)

    def _end_operation(self):
        if self._operation_lock.locked():
            self._operation_lock.release()

    def _validate_ids(self, ids):
        if len(ids) != len(set(ids)):
            return 'Duplicate servo ID'
        unknown = [value for value in ids if value not in self.ids]
        if unknown:
            return 'Unknown servo ID: %s' % unknown
        return ''

    def _wait_complete(self, duration_ms):
        end = time.monotonic() + duration_ms / 1000.0 + self.settle_seconds
        while True:
            remaining = end - time.monotonic()
            if remaining <= 0:
                return
            time.sleep(min(.02, remaining))

    def _wait_with_live_feedback(
            self, goal_handle, frame_index, total, target, duration_ms):
        if self.live_feedback_period <= 0:
            self._wait_complete(duration_ms)
            return
        end = time.monotonic() + duration_ms / 1000.0 + self.settle_seconds
        next_sample = time.monotonic() + self.live_feedback_period
        warned = False
        while True:
            now = time.monotonic()
            remaining = end - now
            if remaining <= 0:
                return
            if now >= next_sample and remaining > 0.08:
                try:
                    with self._driver_lock:
                        read_live = getattr(
                            self.driver, 'read_positions_live',
                            self.driver.read_positions)
                        live = read_live()
                    self._update_cache(live)
                    feedback = self._feedback_message(
                        ExecuteTrajectory.Feedback(), frame_index + 1, total,
                        'live', target, live)
                    goal_handle.publish_feedback(feedback)
                except Exception as exc:
                    if not warned:
                        self.get_logger().warning(
                            'Live feedback read failed: %s' % exc)
                        warned = True
                next_sample = time.monotonic() + self.live_feedback_period
                continue
            time.sleep(min(.02, remaining))

    def _move_callback(self, request, response):
        response.accepted = False
        response.in_tolerance = False
        response.message = ''
        if not self._begin_operation():
            response.message = 'Arm busy: another operation is running'
            response.state = self._cached_state()
            return response
        try:
            ids = [int(value) for value in request.servo_ids]
            targets = [int(value) for value in request.positions]
            if len(ids) != len(targets) or not ids:
                raise ValueError('servo_ids and positions must be non-empty and equal length')
            problem = self._validate_ids(ids)
            if problem:
                raise ValueError(problem)
            if any(not 0 <= value <= 1000 for value in targets):
                raise ValueError('Target pulse outside 0..1000')
            if not 1 <= int(request.duration_ms) <= 30000:
                raise ValueError('duration_ms must be 1..30000')
            tolerance = int(request.tolerance) if request.tolerance else self.default_tolerance
            if not 0 <= tolerance <= 50:
                raise ValueError('tolerance must be 0..50')

            current = self._read()
            goal = list(current)
            for servo_id, target in zip(ids, targets):
                index = self.ids.index(servo_id)
                low, high = self.driver.limits[index]
                if not low <= target <= high:
                    raise ValueError('ID %d target %d outside %d..%d' % (
                        servo_id, target, low, high))
                goal[index] = target
            changed = {
                servo_id: target for servo_id, target in zip(ids, targets)
                if current[self.ids.index(servo_id)] != target
            }
            if changed:
                with self._driver_lock:
                    self.driver.send_targets(changed, int(request.duration_ms))
                self._wait_complete(int(request.duration_ms))
            actual = self._read()
            self._update_cache(actual)
            response.state = self._publish_positions(actual)
            response.accepted = True
            response.in_tolerance = all(
                abs(actual[index] - goal[index]) <= tolerance
                for index in range(len(self.ids)))
            response.message = 'OK' if response.in_tolerance else (
                'Move sent; endpoint outside tolerance %d' % tolerance)
        except Exception as exc:
            response.message = str(exc)
            response.state = self._cached_state()
        finally:
            self._end_operation()
        return response

    def _jog_callback(self, request, response):
        response.accepted = False
        response.in_tolerance = False
        response.message = ''
        response.target = 0
        response.tracking_error = 0
        if not self._begin_operation():
            response.message = 'Arm busy: another operation is running'
            response.state = self._cached_state()
            return response
        try:
            servo_id = int(request.servo_id)
            delta = int(request.delta)
            if servo_id not in self.ids:
                raise ValueError('Unknown servo ID %d' % servo_id)
            if delta == 0:
                raise ValueError('delta must be non-zero')
            if not 0 < int(request.speed_pps) <= 1000:
                raise ValueError('speed_pps must be 1..1000')
            if not 20 <= int(request.min_duration_ms) <= 30000:
                raise ValueError('min_duration_ms must be 20..30000')
            tolerance = int(request.tolerance) if request.tolerance else self.default_tolerance
            if not 0 <= tolerance <= 50:
                raise ValueError('tolerance must be 0..50')
            duration_ms = move_duration(
                delta, int(request.speed_pps), int(request.min_duration_ms))
            if duration_ms > 30000:
                raise ValueError('Calculated duration exceeds 30000 ms')
            current = self._read()
            index = self.ids.index(servo_id)
            target = current[index] + delta
            low, high = self.driver.limits[index]
            if not low <= target <= high:
                raise ValueError('Target %d outside ID %d range %d..%d' % (
                    target, servo_id, low, high))
            with self._driver_lock:
                self.driver.send_targets({servo_id: target}, duration_ms)
            self._wait_complete(duration_ms)
            actual = self._read()
            self._update_cache(actual)
            response.target = target
            response.tracking_error = actual[index] - target
            response.in_tolerance = abs(response.tracking_error) <= tolerance
            response.accepted = True
            response.message = 'OK' if response.in_tolerance else (
                'Tracking error %d pulses (tolerance %d)' % (
                    response.tracking_error, tolerance))
            response.state = self._publish_positions(actual)
        except Exception as exc:
            response.message = str(exc)
            response.state = self._cached_state()
        finally:
            self._end_operation()
        return response

    def _goal_callback(self, goal):
        if not 1 <= len(goal.frames) <= 500:
            return GoalResponse.REJECT
        for frame in goal.frames:
            if not 1 <= int(frame.duration_ms) <= 30000:
                return GoalResponse.REJECT
            if len(frame.positions) != len(self.ids):
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle):
        del goal_handle
        return CancelResponse.ACCEPT

    def _feedback_message(self, feedback, frame_index, total,
                          phase, target, actual):
        feedback.current_frame = int(frame_index)
        feedback.total_frames = int(total)
        feedback.phase = phase
        feedback.target_positions = [int(value) for value in target]
        feedback.actual_positions = [int(value) for value in actual]
        feedback.errors = [
            int(actual[index] - target[index]) for index in range(len(target))
        ]
        return feedback

    def _execute_callback(self, goal_handle):
        goal = goal_handle.request
        result = ExecuteTrajectory.Result()
        result.success = False
        result.canceled = False
        frames = goal.frames
        total = len(frames)
        if not self._begin_operation():
            result.message = 'Arm busy: another operation is running'
            result.final_positions = [int(value) for value in (
                self._last_positions or [0] * len(self.ids))]
            goal_handle.abort()
            return result
        try:
            actual = self._read()
            limits = list(self.driver.limits)
            for frame in frames:
                for index, value in enumerate(frame.positions):
                    low, high = limits[index]
                    if not low <= int(value) <= high:
                        raise ValueError('ID %d target %d outside %d..%d' % (
                            self.ids[index], value, low, high))
            tolerance = int(goal.tolerance) if goal.tolerance else self.default_tolerance
            if not 0 <= tolerance <= 50:
                raise ValueError('tolerance must be 0..50')
            previous_actual = actual[:]
            gripper_in_contact = False

            for index, frame in enumerate(frames):
                if goal_handle.is_cancel_requested:
                    result.canceled = True
                    result.message = 'Cancelled before frame %d was dispatched' % (index + 1)
                    result.final_positions = [int(value) for value in actual]
                    goal_handle.canceled()
                    return result
                target = [int(value) for value in frame.positions]
                duration_ms = int(frame.duration_ms)
                command_target = list(target)
                if gripper_in_contact and self.ids[0] == 1:
                    command_target[0] = actual[0]
                changed = {
                    servo_id: command_target[position]
                    for position, servo_id in enumerate(self.ids)
                    if actual[position] != command_target[position]
                }
                feedback = self._feedback_message(
                    ExecuteTrajectory.Feedback(), index + 1, total,
                    'dispatched', target, actual)
                goal_handle.publish_feedback(feedback)
                if changed:
                    with self._driver_lock:
                        self.driver.send_targets(changed, duration_ms)
                self._wait_with_live_feedback(
                    goal_handle, index, total, target, duration_ms)
                actual = self._read()
                self._update_cache(actual)
                ignore_servo_ids = ()
                if goal.allow_gripper_contact and self.ids[0] == 1:
                    if (not gripper_in_contact
                            and gripper_contact_detected(
                                target[0], previous_actual[0], actual[0])):
                        gripper_in_contact = True
                    if (gripper_in_contact
                            or target[0] == previous_actual[0]):
                        ignore_servo_ids = (1,)
                errors = endpoint_errors(
                    target, actual, limits, tolerance, ignore_servo_ids)
                feedback = self._feedback_message(
                    ExecuteTrajectory.Feedback(), index + 1, total,
                    'actual', target, actual)
                goal_handle.publish_feedback(feedback)
                if errors and not any(reason == 'limit' for _, reason in errors):
                    time.sleep(.35)
                    actual = self._read()
                    errors = endpoint_errors(
                        target, actual, limits, tolerance, ignore_servo_ids)
                    feedback = self._feedback_message(
                        ExecuteTrajectory.Feedback(), index + 1, total,
                        'recheck', target, actual)
                    goal_handle.publish_feedback(feedback)
                if errors:
                    message = '\n'.join([
                        'STOP_AXES ' + format_errors(errors),
                        'READBACK ' + ' '.join(str(value) for value in actual),
                        'NOT_REACHED %d %s' % (
                            index + 1, ' '.join(str(value) for value in target)),
                    ])
                    fault = self._feedback_message(
                        ExecuteTrajectory.Feedback(), index + 1, total,
                        'fault', target, actual)
                    goal_handle.publish_feedback(fault)
                    result.message = message
                    result.final_positions = [int(value) for value in actual]
                    goal_handle.abort()
                    return result
                if index + 1 < total and self.cancel_grace_seconds > 0:
                    # Cancel requests arriving in response to this frame's
                    # completion need a brief window to reach this executor.
                    cancel_end = time.monotonic() + self.cancel_grace_seconds
                    while (time.monotonic() < cancel_end
                           and not goal_handle.is_cancel_requested):
                        time.sleep(.01)
                if goal_handle.is_cancel_requested:
                    result.canceled = True
                    result.message = (
                        'Current frame %d completed; remaining frames cancelled' % (index + 1))
                    result.final_positions = [int(value) for value in actual]
                    goal_handle.canceled()
                    return result
                previous_actual = actual[:]

            result.success = True
            result.message = 'OK'
            result.final_positions = [int(value) for value in actual]
            self._publish_positions(actual, 'trajectory complete')
            goal_handle.succeed()
            return result
        except Exception as exc:
            result.message = 'Execution error: %s' % exc
            result.final_positions = [int(value) for value in (
                self._last_positions or [0] * len(self.ids))]
            goal_handle.abort()
            return result
        finally:
            self._end_operation()

    def shutdown_driver(self):
        if getattr(self, '_action', None) is not None:
            self._action.destroy()
            self._action = None
        try:
            with self._driver_lock:
                self.driver.close()
        except Exception as exc:
            self.get_logger().error('Driver close failed: %s' % exc)


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = None
    try:
        node = ArmNode()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.shutdown_driver()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
