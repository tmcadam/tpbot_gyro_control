import utime
from microbit import *

start_time = utime.ticks_ms()/1000

class GY25:

    def __init__(self, mode="continuous_ascii"):
        uart.init(baudrate=115200, tx=pin0, rx=pin1)
        self.buffer = bytearray()
        self.read_request = False

        self.correction_factor = -0.0043

        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0

    def set_level(self):
        uart.write(bytes([0xA5, 0x54]))

    def set_heading(self):
        uart.write(bytes([0xA5, 0x55]))

    def set_mode(self, mode):
        if mode == 'continuous':
            uart.write(bytes([0xA5]))
            uart.write(bytes([0x52]))
        elif mode == 'single':
            uart.write(bytes([0xA5]))
            uart.write(bytes([0x51]))
        elif mode == 'continuous_ascii':
            uart.write(bytes([0xA5]))
            uart.write(bytes([0x53]))
        else:
            raise ValueError("Invalid mode. Use 'continuous', 'single', or 'continuous_ascii'.")

    def request_single(self):
        uart.write(bytes([0xA5, 0x51]))
        uart.read()  # Clear buffer to avoid stale data
        self.buffer = bytearray()
        self.read_request = True

    def convert_bytes_to_signed_float(self, data):

        raw = (data[0] << 8) | data[1]
        if raw & 0x8000:  # check sign bit
            raw -= 0x10000
        return float(raw)/100.0

    def parse_values(self):
        self.yaw = self.convert_bytes_to_signed_float(self.buffer[1:3])
        self.pitch = self.convert_bytes_to_signed_float(self.buffer[3:5])
        self.roll = self.convert_bytes_to_signed_float(self.buffer[5:7])
        self.buffer = bytearray()  # Clear buffer after parsing

    def read_data(self):

        if uart.any():
            self.buffer.extend(uart.read())
            if self.read_request and len(self.buffer) == 8:
                self.parse_values()
                self.read_request = False

                corrected_yaw = self.yaw + (self.correction_factor * (utime.ticks_ms()/1000-start_time))
                print("Time: {}, Yaw: {:.2f}, Corrected Yaw: {:.2f}".format(
                    (utime.ticks_ms()/1000)-start_time, self.yaw, corrected_yaw))
                utime.sleep_ms(5)

