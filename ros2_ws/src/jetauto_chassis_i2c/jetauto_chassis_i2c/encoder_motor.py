"""Port of the old Hiwonder jetauto_sdk.encoder_motor I2C protocol.

Confirmed registers on the 2023 board at I2C address 0x34:
  register 20: motor module type (3 for this chassis)
  register 50 + motor number: signed speed in -100..100
  register 60: four signed int32 little-endian encoder counters
"""

import struct
import threading
import time

import smbus2


ENCODER_MOTOR_MODULE_ADDRESS = 0x34


class EncoderMotorController:
    def __init__(self, i2c_port=1, motor_type=3,
                 address=ENCODER_MOTOR_MODULE_ADDRESS):
        self.i2c_port = int(i2c_port)
        self.address = int(address)
        self.motor_type = int(motor_type)
        self.lock = threading.RLock()
        self.bus = smbus2.SMBus(self.i2c_port)
        self._write_block(20, [self.motor_type])

    def _write_block(self, register, values):
        with self.lock:
            for attempt in range(3):
                try:
                    self.bus.write_i2c_block_data(
                        self.address, register, list(values))
                    return
                except OSError:
                    if attempt == 2:
                        raise
                    time.sleep(.01)

    @staticmethod
    def _physical_motor_id(motor_id):
        return {1: 3, 2: 4, 3: 1, 4: 2}[int(motor_id)]

    @staticmethod
    def _clamp_speed(speed):
        return max(-100, min(100, int(speed)))

    def set_speed(self, speed, motor_id=None):
        with self.lock:
            if motor_id is None:
                if not 1 <= len(speed) <= 4:
                    raise ValueError('Expected one to four wheel speeds')
                # Preserve the legacy channel-to-physical-motor mapping.
                for index, value in enumerate(speed):
                    physical_id = (3, 4, 1, 2)[index]
                    self._write_block(
                        50 + physical_id, [self._clamp_speed(value)])
                return
            if not 1 <= int(motor_id) <= 4:
                raise ValueError('Invalid motor id')
            physical_id = self._physical_motor_id(motor_id)
            self._write_block(
                50 + physical_id, [self._clamp_speed(speed)])

    def clear_encoder(self, motor_id=None):
        with self.lock:
            if motor_id is None:
                self._write_block(60, [0] * 16)
                return
            if not 1 <= int(motor_id) <= 4:
                raise ValueError('Invalid motor id')
            self._write_block(60 + (int(motor_id) - 1) * 4, [0] * 4)

    def read_encoder(self, motor_id=None):
        with self.lock:
            if motor_id is None:
                data = bytes(self.bus.read_i2c_block_data(
                    self.address, 60, 16))
                return list(struct.unpack('<iiii', data))
            if not 1 <= int(motor_id) <= 4:
                raise ValueError('Invalid motor id')
            data = bytes(self.bus.read_i2c_block_data(
                self.address, 60 + (int(motor_id) - 1) * 4, 4))
            return struct.unpack('<i', data)[0]

    def read_battery_millivolts(self):
        with self.lock:
            return int(self.bus.read_word_data(self.address, 0))

    def close(self):
        with self.lock:
            self.bus.close()
