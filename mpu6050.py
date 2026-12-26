import smbus
import numpy as np
from FIR import IIRFilter

class IMU:
    PWR_MGMT_1 = 0x6B

    def __init__(self, bus_num=1, address=0x68):
        self.bus = smbus.SMBus(bus_num)
        self.address = address

        # Accelerometer biases (m/s)
        self.acc_bias = np.array([
            0.14 - 0.30,
            0.03 - 0.03,
            -0.04
        ])

        # Gyroscope biases (rad/s)
        self.gyro_bias = np.array([
            0.14,
            -0.07,
            0.05
        ])

        # One FIR filter for each sensor axis
        self.acc_filters = [IIRFilter() for _ in range(3)]
        self.gyro_filters = [IIRFilter() for _ in range(3)]

        self.setup()

    def setup(self):
        self.bus.write_byte_data(self.address, self.PWR_MGMT_1, 0)
        self.bus.write_byte_data(self.address, 0x1B, 0b00001000) 
        self.bus.write_byte_data(self.address, 0x1C, 0b00001000)  

    def read_accelerometer(self):
        data = self.bus.read_i2c_block_data(self.address, 0x3B, 6)

        ax = int.from_bytes(data[0:2], "big", signed=True) / 8192.0
        ay = int.from_bytes(data[2:4], "big", signed=True) / 8192.0
        az = int.from_bytes(data[4:6], "big", signed=True) / 8192.0

        acc = np.array([ax, ay, az]) * 9.81
        acc += self.acc_bias

        return tuple(acc)

    def read_filtered_accelerometer(self):
        acc = self.read_accelerometer()

        return tuple(
            filt.update(value)
            for filt, value in zip(self.acc_filters, acc)
        )

    def read_gyroscope(self):
        data = self.bus.read_i2c_block_data(self.address, 0x43, 6)

        gx = int.from_bytes(data[0:2], "big", signed=True) / 65.5
        gy = int.from_bytes(data[2:4], "big", signed=True) / 65.5
        gz = int.from_bytes(data[4:6], "big", signed=True) / 65.5

        gyro = np.deg2rad(np.array([gx, gy, gz]))
        gyro += self.gyro_bias

        return tuple(gyro)

    def read_filtered_gyroscope(self):
        gyro = self.read_gyroscope()

        return tuple(
            filt.update(value)
            for filt, value in zip(self.gyro_filters, gyro)
        )
