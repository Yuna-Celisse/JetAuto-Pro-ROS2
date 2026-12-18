"""ROS 2 replacement for the ROS 1 jetauto_controller_main.py I2C driver."""

import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Empty, Int32MultiArray, UInt16

from .mecanum import MecanumChassis
from .encoder_motor import EncoderMotorController
from .forward_drive import (
    FORWARD_ENCODER_SIGNS,
    MAX_FORWARD_COUNTS,
    RAW_ENCODER_TO_LOGICAL_MOTOR_IDS,
    forward_counts,
    normalize_drive_targets,
    wheel_speed_for_error,
)


class ChassisI2CNode(Node):
    def __init__(self):
        super().__init__('jetauto_chassis_i2c')
        defaults = {
            'i2c_port': 1,
            'address': 0x34,
            'motor_type': 3,
            'a_mm': 103.0,
            'b_mm': 97.0,
            'wheel_diameter_mm': 96.5,
            'pulse_per_cycle': 4320.0,
            'go_factor': 0.90,
            'turn_factor': 0.93,
            'cmd_timeout': 0.5,
            'telemetry_period': 0.1,
            'forward_kp': 0.08,
            'forward_max_speed': 12.0,
            'forward_tolerance': 2,
            'forward_poll_period': 0.02,
            'forward_settle_time': 0.2,
            'forward_timeout': 12.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        controller = EncoderMotorController(
            i2c_port=int(self.get_parameter('i2c_port').value),
            motor_type=int(self.get_parameter('motor_type').value),
            address=int(self.get_parameter('address').value))
        self.mecanum = MecanumChassis(
            a=float(self.get_parameter('a_mm').value),
            b=float(self.get_parameter('b_mm').value),
            wheel_diameter=float(self.get_parameter('wheel_diameter_mm').value),
            pulse_per_cycle=float(self.get_parameter('pulse_per_cycle').value),
            motor_controller=controller)
        self.mecanum.reset_motors()
        self._last_cmd = 0.0
        self._moving = False
        self._last_cmd_values = (0.0, 0.0, 0.0)
        self._last_moving = 0.0
        self._motion_lock = threading.Lock()
        self._forward_active = False
        self._forward_thread = None
        self._drive_cancel_event = None
        self._stop_event = threading.Event()
        self.motor_pub = self.create_publisher(Twist, '/chassis/applied_cmd', 5)
        self.encoder_pub = self.create_publisher(
            Int32MultiArray, '/chassis/encoders', 5)
        self.battery_pub = self.create_publisher(
            UInt16, '/chassis/battery_mv', 5)
        self.drive_result_pub = self.create_publisher(
            Int32MultiArray, '/chassis/drive_result', 5)
        self.create_subscription(
            Twist, '/controller/cmd_vel', self._cmd_callback, 10)
        self.create_subscription(
            Twist, '/cmd_vel', self._app_callback, 10)
        self.create_subscription(
            Int32MultiArray, '/chassis/drive_forward_counts',
            self._drive_callback, 10)
        self.create_subscription(
            Int32MultiArray, '/chassis/drive_counts',
            self._drive_callback, 10)
        self.create_subscription(
            Empty, '/chassis/stop', self._stop_callback, 10)
        self.create_timer(.05, self._watchdog)
        self.create_timer(
            float(self.get_parameter('telemetry_period').value),
            self._telemetry)
        self.get_logger().info(
            'Legacy I2C chassis ready: /dev/i2c-%d address=0x%02x' % (
                int(self.get_parameter('i2c_port').value),
                int(self.get_parameter('address').value)))

    def _apply(self, message, app_limited=False):
        if self._forward_active:
            self.get_logger().warning(
                'Velocity command ignored while encoder drive is active',
                throttle_duration_sec=1.0)
            return
        if app_limited:
            message.linear.x = max(-.1, min(.1, message.linear.x))
            message.linear.y = max(-.1, min(.1, message.linear.y))
            message.angular.z = max(-.3, min(.3, message.angular.z))
        go = float(self.get_parameter('go_factor').value)
        turn = float(self.get_parameter('turn_factor').value)
        linear_x = go * message.linear.x
        linear_y = go * message.linear.y
        angular_z = turn * message.angular.z
        now = time.monotonic()
        speed_up = (
            self._moving
            and now - self._last_moving < .5
            and (abs(self._last_cmd_values[0] - linear_x) > .2
                 or abs(self._last_cmd_values[1] - linear_y) > .2
                 or abs(self._last_cmd_values[2] - angular_z) > 1.0))
        self._last_cmd_values = (linear_x, linear_y, angular_z)
        self._last_cmd = now
        speed_mm = math.hypot(linear_x * 1000.0, linear_y * 1000.0)
        direction = math.atan2(linear_y, linear_x)
        if direction < 0:
            direction += math.pi * 2
        if speed_mm == 0 and angular_z == 0:
            self.mecanum.reset_motors()
            self._moving = False
        else:
            self.mecanum.set_velocity(
                speed_mm, direction, angular_z, speed_up=speed_up)
            self._moving = True
            self._last_moving = now
        self.motor_pub.publish(message)

    def _cmd_callback(self, message):
        self._apply(message, app_limited=False)

    def _app_callback(self, message):
        self._apply(message, app_limited=True)

    def _watchdog(self):
        if self._forward_active:
            return
        if (self._moving
                and time.monotonic() - self._last_cmd
                > float(self.get_parameter('cmd_timeout').value)):
            self.mecanum.reset_motors()
            self._moving = False
            self._last_cmd_values = (0.0, 0.0, 0.0)

    def _telemetry(self):
        try:
            counts = self.mecanum.motor_controller.read_encoder()
            enc = Int32MultiArray()
            enc.data = [int(value) for value in counts]
            self.encoder_pub.publish(enc)
            battery = UInt16()
            battery.data = int(
                self.mecanum.motor_controller.read_battery_millivolts())
            self.battery_pub.publish(battery)
        except Exception as exc:
            self.get_logger().warning(
                'I2C telemetry failed: %s' % exc, throttle_duration_sec=1.0)

    def _drive_callback(self, message):
        try:
            targets = normalize_drive_targets(
                list(message.data), MAX_FORWARD_COUNTS)
        except ValueError as exc:
            self.get_logger().error('Invalid encoder drive request: %s' % exc)
            return

        cancel_event = threading.Event()
        with self._motion_lock:
            if self._forward_active:
                self.get_logger().warning(
                    'Encoder drive already active; request ignored')
                return
            self._forward_active = True
            self._drive_cancel_event = cancel_event
            self._moving = False
            self._last_cmd_values = (0.0, 0.0, 0.0)
            thread = threading.Thread(
                target=self._run_forward_drive,
                args=(targets, cancel_event),
                name='forward-encoder-drive',
                daemon=True)
            self._forward_thread = thread
            thread.start()

    def _stop_callback(self, _message):
        self._request_stop('ROS stop request')

    def _request_stop(self, reason):
        cancel_event = self._drive_cancel_event
        if cancel_event is not None:
            cancel_event.set()
        with self._motion_lock:
            self._moving = False
            self._last_cmd_values = (0.0, 0.0, 0.0)
            try:
                self.mecanum.reset_motors()
                self.get_logger().info('Chassis stopped: %s' % reason)
            except Exception as exc:
                self.get_logger().error('Could not stop chassis motors: %s' % exc)

    def _set_raw_wheel_speeds(self, speeds):
        """Write speeds ordered like EncoderMotorController.read_encoder()."""
        for index, speed in enumerate(speeds):
            self.mecanum.motor_controller.set_speed(
                int(round(speed)),
                motor_id=RAW_ENCODER_TO_LOGICAL_MOTOR_IDS[index])

    def _run_forward_drive(self, targets, cancel_event):
        controller = self.mecanum.motor_controller
        tolerance = max(0, int(self.get_parameter('forward_tolerance').value))
        poll_period = max(
            0.01, float(self.get_parameter('forward_poll_period').value))
        settle_time = max(
            0.0, float(self.get_parameter('forward_settle_time').value))
        timeout = max(
            poll_period, float(self.get_parameter('forward_timeout').value))
        gain = float(self.get_parameter('forward_kp').value)
        max_speed = max(
            1, min(100, int(self.get_parameter('forward_max_speed').value)))
        actual = [0, 0, 0, 0]
        timed_out = False
        cancelled = False
        stopped_for_settle_at = None
        start = None

        try:
            self.mecanum.reset_motors()
            time.sleep(.05)
            start = controller.read_encoder()
            deadline = time.monotonic() + timeout
            self.get_logger().info(
                'Closed-loop forward drive started: target=%s start=%s' % (
                    targets, start))

            while (not self._stop_event.is_set()
                   and not cancel_event.is_set()):
                current = controller.read_encoder()
                actual = forward_counts(start, current)
                errors = [
                    targets[index] - actual[index] for index in range(4)]
                within_tolerance = all(
                    abs(error) <= tolerance for error in errors)

                if within_tolerance:
                    if stopped_for_settle_at is None:
                        with self._motion_lock:
                            self.mecanum.reset_motors()
                        stopped_for_settle_at = time.monotonic()
                    elif time.monotonic() - stopped_for_settle_at >= settle_time:
                        break
                else:
                    stopped_for_settle_at = None
                    forward_speeds = [
                        wheel_speed_for_error(error, gain, max_speed)
                        for error in errors
                    ]
                    raw_speeds = [
                        forward_speeds[index] * FORWARD_ENCODER_SIGNS[index]
                        for index in range(4)
                    ]
                    with self._motion_lock:
                        if cancel_event.is_set() or self._stop_event.is_set():
                            break
                        self._set_raw_wheel_speeds(raw_speeds)

                if time.monotonic() >= deadline:
                    timed_out = True
                    break
                time.sleep(poll_period)
            cancelled = cancel_event.is_set()
        except Exception as exc:
            self.get_logger().error(
                'Closed-loop forward drive failed: %s' % exc)
        finally:
            try:
                with self._motion_lock:
                    self.mecanum.reset_motors()
                if start is not None:
                    current = controller.read_encoder()
                    actual = forward_counts(start, current)
            except Exception as exc:
                self.get_logger().error(
                    'Could not read final encoders after stopping: %s' % exc)
            with self._motion_lock:
                self._forward_active = False
                self._forward_thread = None
                if self._drive_cancel_event is cancel_event:
                    self._drive_cancel_event = None

        result = Int32MultiArray()
        result.data = [int(value) for value in actual]
        self.drive_result_pub.publish(result)
        if cancelled:
            self.get_logger().info(
                'Encoder drive stopped early: target=%s actual=%s' % (
                    targets, actual))
        elif timed_out:
            self.get_logger().warning(
                'Closed-loop forward drive timed out: target=%s actual=%s' % (
                    targets, actual))
        else:
            self.get_logger().info(
                'Closed-loop forward drive finished: target=%s actual=%s' % (
                    targets, actual))

    def destroy_node(self):
        try:
            self._stop_event.set()
            cancel_event = self._drive_cancel_event
            if cancel_event is not None:
                cancel_event.set()
            thread = self._forward_thread
            if thread is not None:
                thread.join(timeout=1.0)
            self.mecanum.reset_motors()
            self.mecanum.motor_controller.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ChassisI2CNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
