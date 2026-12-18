"""SSH-friendly ROS 2 client for the 3D chassis motion panel."""

import os
import select
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Empty, Int32MultiArray, UInt16

from .forward_drive import MAX_FORWARD_COUNTS


MAX_LINEAR_SPEED = 0.25
MAX_ANGULAR_SPEED = 0.80
TELEOP_COMMAND_TIMEOUT = 0.40
DRIVE_RESULT_TIMEOUT = 20.0


class ChassisClient(Node):
    def __init__(self):
        super().__init__('jetauto_chassis_client')
        self.cmd_pub = self.create_publisher(Twist, '/controller/cmd_vel', 10)
        self.drive_pub = self.create_publisher(
            Int32MultiArray, '/chassis/drive_counts', 10)
        self.stop_pub = self.create_publisher(Empty, '/chassis/stop', 10)
        self.create_subscription(
            Int32MultiArray, '/chassis/encoders', self._encoder_callback, 10)
        self.create_subscription(
            UInt16, '/chassis/battery_mv', self._battery_callback, 10)
        self.create_subscription(
            Int32MultiArray, '/chassis/drive_result',
            self._drive_result_callback, 10)
        self.encoders = None
        self.battery_mv = None
        self.drive_result = None

    def _encoder_callback(self, message):
        self.encoders = [int(value) for value in message.data]

    def _battery_callback(self, message):
        self.battery_mv = int(message.data)

    def _drive_result_callback(self, message):
        self.drive_result = [int(value) for value in message.data]

    def wait_connections(self, timeout=4.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.04)
            if (self.count_publishers('/chassis/encoders') > 0
                    and self.count_publishers('/chassis/battery_mv') > 0
                    and self.count_subscribers('/controller/cmd_vel') > 0
                    and self.count_subscribers('/chassis/drive_counts') > 0
                    and self.count_subscribers('/chassis/stop') > 0):
                return True
        return False

    def publish_twist(self, vx=0.0, vy=0.0, wz=0.0):
        message = Twist()
        message.linear.x = float(vx)
        message.linear.y = float(vy)
        message.angular.z = float(wz)
        self.cmd_pub.publish(message)

    def publish_stop(self):
        self.publish_twist()
        self.stop_pub.publish(Empty())

    def state_line(self):
        if self.encoders is None or self.battery_mv is None:
            return None
        return 'STATE %s %d' % (
            ' '.join(str(value) for value in self.encoders),
            self.battery_mv)

    def wait_state(self, timeout=4.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.04)
            if self.state_line() is not None:
                return self.state_line()
        return None


def print_line(line):
    if line is not None:
        print(line, flush=True)


def parse_velocity(line):
    parts = line.split()
    if len(parts) != 3:
        raise ValueError('velocity expects: vx vy wz')
    values = [float(part) for part in parts]
    if abs(values[0]) > MAX_LINEAR_SPEED or abs(values[1]) > MAX_LINEAR_SPEED:
        raise ValueError('linear velocity exceeds %.2f m/s' % MAX_LINEAR_SPEED)
    if abs(values[2]) > MAX_ANGULAR_SPEED:
        raise ValueError('angular velocity exceeds %.2f rad/s' % MAX_ANGULAR_SPEED)
    return values


def parse_drive(line):
    parts = line.split()
    if len(parts) not in (2, 5):
        raise ValueError('drive expects one or four integer targets')
    values = [int(part) for part in parts[1:]]
    if len(values) == 1:
        values *= 4
    if any(value == 0 or abs(value) > MAX_FORWARD_COUNTS for value in values):
        raise ValueError(
            'drive targets must be non-zero and within ±%d counts'
            % MAX_FORWARD_COUNTS)
    return values


def run_state(client):
    if not client.wait_connections():
        print('ERROR chassis ROS topics unavailable', flush=True)
        return 86
    line = client.wait_state()
    if line is None:
        print('ERROR chassis telemetry timeout', flush=True)
        return 1
    print_line(line)
    return 0


def run_teleop(client):
    if not client.wait_connections():
        print('ERROR chassis ROS topics unavailable', flush=True)
        return 86
    print('READY', flush=True)
    velocity = (0.0, 0.0, 0.0)
    velocity_stamp = 0.0
    last_twist_publish = 0.0
    last_telemetry = 0.0
    pending_result = False
    drive_deadline = 0.0
    published_zero = False
    stdin_fd = sys.stdin.buffer.fileno()
    input_buffer = b''

    try:
        while rclpy.ok():
            rclpy.spin_once(client, timeout_sec=0)
            now = time.monotonic()

            if select.select([stdin_fd], [], [], 0)[0]:
                chunk = os.read(stdin_fd, 4096)
                if not chunk:
                    break
                input_buffer += chunk
                while b'\n' in input_buffer:
                    raw_line, input_buffer = input_buffer.split(b'\n', 1)
                    line = raw_line.decode('utf-8', 'replace').strip()
                    if not line:
                        continue
                    now = time.monotonic()
                    try:
                        if line == 'zero':
                            velocity = (0.0, 0.0, 0.0)
                            velocity_stamp = now
                            client.publish_twist()
                            published_zero = True
                            last_twist_publish = now
                        elif line == 'stop':
                            velocity = (0.0, 0.0, 0.0)
                            velocity_stamp = now
                            client.publish_stop()
                            published_zero = True
                            last_twist_publish = now
                            print('STOPPED', flush=True)
                        elif line == 'drive' or line.startswith('drive '):
                            targets = parse_drive(line)
                            velocity = (0.0, 0.0, 0.0)
                            velocity_stamp = now
                            client.publish_twist()
                            last_twist_publish = now
                            request = Int32MultiArray()
                            request.data = targets
                            client.drive_result = None
                            client.drive_pub.publish(request)
                            pending_result = True
                            drive_deadline = now + DRIVE_RESULT_TIMEOUT
                            print(
                                'DRIVE_START %s'
                                % ' '.join(str(value) for value in targets),
                                flush=True)
                        else:
                            velocity = tuple(parse_velocity(line))
                            velocity_stamp = now
                            published_zero = False
                            client.publish_twist(*velocity)
                            last_twist_publish = now
                    except ValueError as exc:
                        print('ERROR %s' % exc, flush=True)

            if now - velocity_stamp > TELEOP_COMMAND_TIMEOUT:
                if not published_zero:
                    client.publish_twist()
                    published_zero = True
                    last_twist_publish = now
                velocity = (0.0, 0.0, 0.0)
            elif (any(abs(value) > 0 for value in velocity)
                  and now - last_twist_publish >= .05):
                client.publish_twist(*velocity)
                last_twist_publish = now

            if pending_result:
                if client.drive_result is not None:
                    print_line(
                        'DRIVE_RESULT %s' % ' '.join(
                            str(value) for value in client.drive_result))
                    pending_result = False
                elif now >= drive_deadline:
                    print('ERROR drive result timeout', flush=True)
                    pending_result = False

            if now - last_telemetry >= .20:
                print_line(client.state_line())
                last_telemetry = now
            time.sleep(.01)
    finally:
        client.publish_stop()
        rclpy.spin_once(client, timeout_sec=.05)
    return 0


def main(argv=None):
    arguments = list(sys.argv[1:] if argv is None else argv)
    if not arguments or arguments[0] not in ('state', 'teleop'):
        print('Usage: chassis_client state|teleop', file=sys.stderr)
        return 2
    rclpy.init(args=[])
    client = ChassisClient()
    try:
        if arguments[0] == 'state':
            return run_state(client)
        return run_teleop(client)
    except KeyboardInterrupt:
        try:
            client.publish_stop()
        except Exception:
            pass
        return 0
    finally:
        client.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
