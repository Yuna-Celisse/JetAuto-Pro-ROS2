"""Persistent UART transport extracted from the verified Arm/ReadUART.py driver.

Commands are single-servo Lobot packets. Positions are raw 0..1000 pulses.
The driver enables unloaded servos and repairs an undersized VIN protection
limit before motion, but does not apply temperature or collision gates.
Callers validate absolute limits before writing.
"""

import os
import signal
import statistics
import struct
import subprocess
import time

from .planner import SERVO_IDS

try:
    import fcntl
except ImportError:  # Allows packet/planner tests on non-POSIX build hosts.
    fcntl = None


class ArmDriverError(RuntimeError):
    pass


def move_packet(servo_id, position, duration_ms):
    body = struct.pack('<BBBHH', int(servo_id), 7, 1, int(position), int(duration_ms))
    return bytes([85, 85]) + body + bytes([255 - (sum(body) & 255)])


def stop_packet(servo_id):
    body = struct.pack('<BBB', int(servo_id), 3, 12)
    return b'UU' + body + bytes([255 - (sum(body) & 255)])


def load_packet(servo_id, enable=True):
    """SERIAL_SERVO_LOAD_OR_UNLOAD_WRITE (31); 1 enables servo torque."""
    body = struct.pack('<BBBB', int(servo_id), 4, 31, 1 if enable else 0)
    return bytes([85, 85]) + body + bytes([255 - (sum(body) & 255)])


def voltage_limit_packet(servo_id, low_mv, high_mv):
    """SERIAL_SERVO_VIN_LIMIT_WRITE (22), millivolts, little-endian."""
    body = struct.pack(
        '<BBBHH', int(servo_id), 7, 22, int(low_mv), int(high_mv))
    return bytes([85, 85]) + body + bytes([255 - (sum(body) & 255)])


class MockArm:
    """Deterministic in-memory backend used for offline ROS 2 smoke tests."""

    def __init__(self, ids=SERVO_IDS, soft_limits=None,
                 initial=(553, 199, 407, 600, 509, 672)):
        self.ids = tuple(ids)
        self.limits = list(soft_limits or [(0, 700)] + [(0, 1000)] * 5)
        self.positions = list(initial)
        self.sent = []

    def open(self):
        return None

    def close(self):
        return None

    def read_positions(self):
        return list(self.positions)

    def read_positions_live(self):
        return list(self.positions)

    def read_joint(self, sid):
        return self.positions[self.ids.index(sid)]

    def read_load_states(self):
        return {servo_id: 1 for servo_id in self.ids}

    def read_voltages(self):
        return {servo_id: 0 for servo_id in self.ids}

    def read_voltage_limits(self):
        return {servo_id: (0, 0) for servo_id in self.ids}

    def ensure_voltage_limits(self, high_mv=14000):
        return []

    def send_targets(self, targets, duration_ms):
        self.sent.append((int(duration_ms), dict(targets)))
        for servo_id, position in targets.items():
            self.positions[self.ids.index(servo_id)] = int(position)


    def stop_joint(self, servo_id):
        self.sent.append((0, {servo_id: None}))


class ArmUart:
    """Own one half-duplex UART session for the lifetime of the ROS 2 node."""

    def __init__(self, port='/dev/ttyTHS1', baudrate=115200,
                 ids=SERVO_IDS, soft_limits=None, manage_getty=False):
        self.port = port
        self.baudrate = int(baudrate)
        self.ids = tuple(int(value) for value in ids)
        if len(self.ids) != 6 or len(set(self.ids)) != 6:
            raise ArmDriverError('Expected six unique servo IDs')
        if soft_limits is None:
            soft_limits = [(0, 700)] + [(0, 1000)] * 5
        if len(soft_limits) != 6 or any(
                not 0 <= low < high <= 1000 for low, high in soft_limits):
            raise ArmDriverError('Invalid soft limits')
        self.soft_limits = list(soft_limits)
        self.manage_getty = bool(manage_getty)
        self.limits = list(soft_limits)
        self._serial = None
        self._tx = None
        self._rx = None
        self._gpio = None
        self._lock_file = None
        self._opened = False
        self._last_positions = None
        self._load_states = {servo_id: None for servo_id in self.ids}

    def _service(self, action):
        subprocess.run(['systemctl', action, 'nvgetty'], check=True)

    def open(self):
        if self._opened:
            return
        if fcntl is None:
            raise ArmDriverError('fcntl is required on the Jetson')
        self._lock_file = open('/run/jetauto-position.lock', 'a')
        fcntl.flock(self._lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        signal.signal(signal.SIGHUP, signal.SIG_IGN)
        try:
            import Jetson.GPIO as gpio
            import serial
        except ImportError as exc:
            raise ArmDriverError('Missing serial or Jetson.GPIO dependency: %s' % exc)
        if self.manage_getty:
            if subprocess.check_output(['systemctl', 'is-active', 'nvgetty']).strip() != b'active':
                raise ArmDriverError('nvgetty is not active')
            if b'ttyTHS1' in subprocess.check_output(['who']):
                raise ArmDriverError('ttyTHS1 has an active login')
        gpio.setmode(gpio.BCM)
        if not all(gpio.gpio_function(pin) == -1 for pin in (17, 27)):
            raise ArmDriverError('GPIO 17/27 already configured')
        self._gpio = gpio
        getty_stopped = False
        try:
            if self.manage_getty:
                self._service('stop')
                getty_stopped = True
            self._serial = serial.Serial(
                self.port, self.baudrate, timeout=.009, exclusive=True)
            gpio.setup(17, gpio.OUT, initial=0)
            gpio.setup(27, gpio.OUT, initial=1)
            self._tx = open('/sys/class/gpio/gpio14/value', 'wb', buffering=0)
            self._rx = open('/sys/class/gpio/gpio50/value', 'wb', buffering=0)
            raw = self._read_pose(21)
            self.limits = [
                (max(low, raw_low), min(high, raw_high))
                for (low, high), (raw_low, raw_high) in zip(self.soft_limits, raw)
            ]
            if any(low >= high for low, high in self.limits):
                raise ArmDriverError('Empty intersection of hardware and soft limits')
            self._opened = True
        except Exception:
            self._close_io()
            if getty_stopped:
                self._service('reset-failed')
                self._service('start')
            raise

    def _close_io(self):
        for stream in (self._tx, self._rx):
            try:
                if stream is not None:
                    stream.close()
            except OSError:
                pass
        self._tx = self._rx = None
        if self._gpio is not None:
            try:
                self._gpio.cleanup()
            except Exception:
                pass
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
        self._serial = None

    def close(self):
        if not self._opened and self._serial is None:
            return
        self._opened = False
        self._close_io()
        if self.manage_getty:
            try:
                self._service('reset-failed')
                self._service('start')
            except Exception:
                pass
        if self._lock_file is not None:
            try:
                fcntl.flock(self._lock_file, fcntl.LOCK_UN)
                self._lock_file.close()
            except OSError:
                pass
            self._lock_file = None

    def _read_pose(
            self, cmd=28, channels=None, samples_required=2,
            max_spread=5, max_attempts=None):
        if self._serial is None or self._tx is None or self._rx is None:
            raise ArmDriverError('UART is not open')
        channels = tuple(channels or self.ids)
        samples = {servo_id: [] for servo_id in channels}
        attempts = max_attempts or len(channels) * 72
        for attempt in range(attempts):
            servo_id = channels[attempt % len(channels)]
            if len(samples[servo_id]) >= samples_required:
                continue
            delay = (.00049, .00052, .00055)[(attempt // len(channels)) % 3]
            request = bytes([
                85, 85, servo_id, 3, cmd,
                255 - ((servo_id + 3 + cmd) & 255),
            ])
            self._rx.write(b'0')
            self._tx.write(b'1')
            time.sleep(.002)
            self._serial.reset_input_buffer()
            self._serial.write(request)
            until = time.perf_counter() + delay
            while time.perf_counter() < until:
                pass
            self._tx.write(b'0')
            self._rx.write(b'1')
            expected = 10 if cmd == 21 else 8
            response = self._serial.read(expected)
            if (len(response) == expected
                    and response[:5] == bytes([85, 85, servo_id, expected - 3, cmd])
                    and sum(response[2:]) % 256 == 255):
                if cmd == 21:
                    low, high = struct.unpack('<HH', response[5:9])
                    if 0 <= low < high <= 1000:
                        samples[servo_id].append((low, high))
                    continue
                value = int.from_bytes(response[5:-1], 'little')
                if value <= 1000:
                    samples[servo_id].append(value)

        if cmd == 21:
            if any(len(values) != 2 or values[0] != values[1]
                   for values in samples.values()):
                raise ArmDriverError('Invalid or missing servo limits; retry')
            return [samples[servo_id][0] for servo_id in channels]
        if any(len(values) < samples_required for values in samples.values()):
            raise ArmDriverError('No reliable feedback; read again')
        if samples_required >= 2 and any(
                max(values) - min(values) > max_spread
                for values in samples.values()):
            raise ArmDriverError('No reliable feedback; read again')
        if samples_required == 1:
            return [samples[servo_id][0] for servo_id in channels]
        return [round(statistics.mean(samples[servo_id])) for servo_id in channels]

    def read_positions(self):
        if not self._opened:
            raise ArmDriverError('UART is not open')
        positions = self._read_pose(28)
        self._last_positions = list(positions)
        return positions

    def read_positions_live(self):
        if not self._opened:
            raise ArmDriverError('UART is not open')
        positions = self._read_pose(
            28, samples_required=1, max_attempts=len(self.ids) * 4)
        self._last_positions = list(positions)
        return positions

    def read_joint(self, sid):
        if not self._opened or sid not in self.ids:
            raise ArmDriverError('Invalid joint read')
        return self._read_pose(28, channels=(sid,), samples_required=1, max_attempts=4)[0]

    def _read_single_byte(self, servo_id, command, attempts=12):
        if self._serial is None or self._tx is None or self._rx is None:
            raise ArmDriverError('UART is not open')
        for attempt in range(attempts):
            delay = (.00049, .00052, .00055)[attempt % 3]
            request = bytes([
                85, 85, servo_id, 3, command,
                255 - ((servo_id + 3 + command) & 255),
            ])
            self._rx.write(b'0')
            self._tx.write(b'1')
            time.sleep(.002)
            self._serial.reset_input_buffer()
            self._serial.write(request)
            until = time.perf_counter() + delay
            while time.perf_counter() < until:
                pass
            self._tx.write(b'0')
            self._rx.write(b'1')
            response = self._serial.read(7)
            if (len(response) == 7
                    and response[:5] == bytes(
                        [85, 85, servo_id, 4, command])
                    and sum(response[2:]) % 256 == 255):
                return int(response[5])
        raise ArmDriverError(
            'No response for command %d from servo %d' % (
                command, servo_id))

    def read_load_states(self):
        if not self._opened:
            raise ArmDriverError('UART is not open')
        # SERIAL_SERVO_LOAD_OR_UNLOAD_READ = 32. 1 means loaded/enabled.
        states = {
            servo_id: self._read_single_byte(servo_id, 32)
            for servo_id in self.ids
        }
        self._load_states.update(states)
        return states

    def _read_voltage(self, servo_id, attempts=12):
        if self._serial is None or self._tx is None or self._rx is None:
            raise ArmDriverError('UART is not open')
        for attempt in range(attempts):
            delay = (.00049, .00052, .00055)[attempt % 3]
            request = bytes([85, 85, servo_id, 3, 27, 255 - ((servo_id + 30) & 255)])
            self._rx.write(b'0')
            self._tx.write(b'1')
            time.sleep(.002)
            self._serial.reset_input_buffer()
            self._serial.write(request)
            until = time.perf_counter() + delay
            while time.perf_counter() < until:
                pass
            self._tx.write(b'0')
            self._rx.write(b'1')
            response = self._serial.read(8)
            if (len(response) == 8
                    and response[:5] == bytes([85, 85, servo_id, 5, 27])
                    and sum(response[2:]) % 256 == 255):
                return int.from_bytes(response[5:7], 'little')
        raise ArmDriverError(
            'No voltage response from servo %d' % servo_id)

    def read_voltages(self):
        if not self._opened:
            raise ArmDriverError('UART is not open')
        return {
            servo_id: self._read_voltage(servo_id)
            for servo_id in self.ids
        }

    def _read_voltage_limit(self, servo_id, attempts=12):
        if self._serial is None or self._tx is None or self._rx is None:
            raise ArmDriverError('UART is not open')
        for attempt in range(attempts):
            delay = (.00049, .00052, .00055)[attempt % 3]
            request = bytes([85, 85, servo_id, 3, 23, 255 - ((servo_id + 26) & 255)])
            self._rx.write(b'0')
            self._tx.write(b'1')
            time.sleep(.002)
            self._serial.reset_input_buffer()
            self._serial.write(request)
            until = time.perf_counter() + delay
            while time.perf_counter() < until:
                pass
            self._tx.write(b'0')
            self._rx.write(b'1')
            response = self._serial.read(10)
            if (len(response) == 10
                    and response[:5] == bytes([85, 85, servo_id, 7, 23])
                    and sum(response[2:]) % 256 == 255):
                return struct.unpack('<HH', response[5:9])
        raise ArmDriverError(
            'No voltage-limit response from servo %d' % servo_id)

    def read_voltage_limits(self):
        if not self._opened:
            raise ArmDriverError('UART is not open')
        return {
            servo_id: self._read_voltage_limit(servo_id)
            for servo_id in self.ids
        }

    def write_voltage_limit(self, servo_id, low_mv, high_mv):
        self._write_packets(
            voltage_limit_packet(servo_id, low_mv, high_mv))
        time.sleep(.08)
        actual_low, actual_high = self._read_voltage_limit(servo_id)
        if (actual_low, actual_high) != (int(low_mv), int(high_mv)):
            raise ArmDriverError(
                'Servo %d voltage limit write failed: %d..%d' % (
                    servo_id, actual_low, actual_high))

    def ensure_voltage_limits(self, high_mv=14000):
        if not self._opened:
            raise ArmDriverError('UART is not open')
        load_states = self.read_load_states()
        voltages = self.read_voltages()
        limits = self.read_voltage_limits()
        changes = []
        for servo_id in self.ids:
            low, high = limits[servo_id]
            if high < high_mv and (
                    load_states[servo_id] != 1
                    or voltages[servo_id] > high):
                self.write_voltage_limit(servo_id, max(4500, low), high_mv)
                changes.append((servo_id, high, int(high_mv)))
        return changes

    def stop_joint(self, servo_id):
        if not self._opened or servo_id not in self.ids:
            raise ArmDriverError('Invalid joint stop')
        self._write_packets(stop_packet(servo_id))

    def _write_packets(self, packets):
        if not packets:
            return
        self._rx.write(b'0')
        self._tx.write(b'1')
        time.sleep(.002)
        if self._serial.write(bytes(packets)) != len(packets):
            raise ArmDriverError('Short UART write')
        self._serial.flush()
        time.sleep(.012)
        self._tx.write(b'0')
        self._rx.write(b'1')

    def send_targets(self, targets, duration_ms):
        if not self._opened:
            raise ArmDriverError('UART is not open')
        if not 1 <= int(duration_ms) <= 30000:
            raise ArmDriverError('Duration out of range')
        action_items = []
        for servo_id, position in targets.items():
            if servo_id not in self.ids:
                raise ArmDriverError('Unknown servo ID')
            action_items.append((int(servo_id), int(position)))

        # ID 1 and ID 7 can be left unloaded by the vendor app or servo
        # protection. Commit the current position with no torque first, then
        # enable load in a separate frame, then send the real move packet.
        need_load = [
            servo_id for servo_id in targets
            if self._load_states.get(servo_id) != 1
        ]
        if need_load:
            if self._last_positions is not None:
                hold_packets = bytearray()
                for servo_id in need_load:
                    current = int(
                        self._last_positions[self.ids.index(servo_id)])
                    hold_packets.extend(move_packet(servo_id, current, 20))
                self._write_packets(hold_packets)
                time.sleep(.025)
            for servo_id in need_load:
                state = 0
                for _attempt in range(3):
                    self._write_packets(load_packet(servo_id, True))
                    time.sleep(.08)
                    state = self._read_single_byte(servo_id, 32)
                    if state == 1:
                        break
                self._load_states[servo_id] = state
                if state != 1:
                    raise ArmDriverError(
                        'Servo %d refused load (state=%d)' % (
                            servo_id, state))

        move_packets = bytearray()
        for servo_id, position in action_items:
            move_packets.extend(move_packet(servo_id, position, duration_ms))
        self._write_packets(move_packets)
