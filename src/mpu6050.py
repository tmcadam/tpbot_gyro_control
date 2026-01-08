from microbit import i2c
import math
import time

# Helper function
def bytes_to_int16(b):
    val = b[0] << 8 | b[1]
    if val & 0 x8000:
        val -= 0x10000
    return val


class MPU6050Madgwick:
    ADDRESS = 0x68

    # ---------------------------
    # Public API:
    #   sensor = MPU6050Madgwick()
    #   sensor.calibrate_gyro()
    #   roll, pitch, yaw = sensor.update()
    # ---------------------------

    def __init__(self, beta=0.08, dt_clip_min=0.003, dt_clip_max=0.03):

        i2c.init()

        self.beta = beta
        self.dt_clip_min = dt_clip_min
        self.dt_clip_max = dt_clip_max

        self.zero_yaw = 0
        self.zero_pitch = 0
        self.zero_roll = 0

        self.q0 = 1
        self.q1 = 0
        self.q2 = 0
        self.q3 = 0

        self.last_time = time.ticks_ms()
        self.gyro_bias = [0, 0, 0]

        # Initialize MPU6050
        i2c.write(self.ADDRESS, bytes([0x6B, 0]))  # wake
        i2c.write(self.ADDRESS, bytes([0x1B, 0]))  # gyro ±250dps
        i2c.write(self.ADDRESS, bytes([0x1C, 0]))  # accel ±2g

    # ---------------------------
    # Utility I2C
    # ---------------------------
    def _read_bytes(self, reg, length):
        i2c.write(self.ADDRESS, bytes([reg]), repeat=True)
        return i2c.read(self.ADDRESS, length)


    # In the class:
    def _read_raw(self):
        d = self._read_bytes(0x3B, 14)

        ax = bytes_to_int16(d[0:2]) / 16384
        ay = bytes_to_int16(d[2:4]) / 16384
        az = bytes_to_int16(d[4:6]) / 16384

        gx = bytes_to_int16(d[8:10]) / 131 - self.gyro_bias[0]
        gy = bytes_to_int16(d[10:12]) / 131 - self.gyro_bias[1]
        gz = bytes_to_int16(d[12:14]) / 131 - self.gyro_bias[2]

        # Convert gyro from deg/s → rad/s
        gx = math.radians(gx)
        gy = math.radians(gy)
        gz = math.radians(gz)

        return ax, ay, az, gx, gy, gz

    # ---------------------------
    # Gyro calibration
    # ---------------------------
    def calibrate_gyro(self, samples=200):
        sx = sy = sz = 0
        for _ in range(samples):
            _, _, _, gx_raw, gy_raw, gz_raw = self._read_raw()
            # Undo rad conversion for bias collecting
            gx_raw = math.degrees(gx_raw)
            gy_raw = math.degrees(gy_raw)
            gz_raw = math.degrees(gz_raw)
            sx += gx_raw
            sy += gy_raw
            sz += gz_raw
            time.sleep_ms(5)
        self.gyro_bias = [sx / samples, sy / samples, sz / samples]

    # ---------------------------
    # Madgwick IMU-only update
    # ---------------------------
    def _madgwick_update_imu(self, ax, ay, az, gx, gy, gz, dt):
        q0, q1, q2, q3 = self.q0, self.q1, self.q2, self.q3
        beta = self.beta

        norm = math.sqrt(ax*ax + ay*ay + az*az)
        if norm == 0:
            return
        ax /= norm; ay /= norm; az /= norm

        f1 = 2*(q1*q3 - q0*q2) - ax
        f2 = 2*(q0*q1 + q2*q3) - ay
        f3 = 2*(0.5 - q1*q1 - q2*q2) - az

        J_11or24 = 2*q2
        J_12or23 = 2*q3
        J_13or22 = 2*q0
        J_14or21 = 2*q1

        # Gradient descent
        s0 = J_14or21*f2 - J_11or24*f1
        s1 = J_12or23*f1 + J_13or22*f2 - 4*q1*f3
        s2 = J_12or23*f2 - J_13or22*f1 - 4*q2*f3
        s3 = J_14or21*f1 + J_11or24*f2
        norm = math.sqrt(s0*s0 + s1*s1 + s2*s2 + s3*s3)
        s0 /= norm; s1 /= norm; s2 /= norm; s3 /= norm

        # Integrate rate of change of quaternion
        qDot0 = 0.5 * (-q1*gx - q2*gy - q3*gz) - beta*s0
        qDot1 = 0.5 * ( q0*gx + q2*gz - q3*gy) - beta*s1
        qDot2 = 0.5 * ( q0*gy - q1*gz + q3*gx) - beta*s2
        qDot3 = 0.5 * ( q0*gz + q1*gy - q2*gx) - beta*s3

        q0 += qDot0 * dt
        q1 += qDot1 * dt
        q2 += qDot2 * dt
        q3 += qDot3 * dt

        # Normalize quaternion
        norm = math.sqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3)
        self.q0 = q0 / norm
        self.q1 = q1 / norm
        self.q2 = q2 / norm
        self.q3 = q3 / norm

    def calc_roll(self):
        q0, q1, q2, q3 = self.q0, self.q1, self.q2, self.q3
        return math.degrees(math.atan2(2*(q0*q1 + q2*q3),
                                       1 - 2*(q1*q1 + q2*q2))) - self.zero_roll

    def calc_pitch(self):
        q0, q1, q2, q3 = self.q0, self.q1, self.q2, self.q3
        return math.degrees(math.asin(2*(q0*q2 - q3*q1))) - self.zero_pitch

    def _raw_yaw(self):
        q0, q1, q2, q3 = self.q0, self.q1, self.q2, self.q3
        yaw = math.degrees(math.atan2(2*(q0*q3 + q1*q2),
                                       1 - 2*(q2*q2 + q3*q3)))
        # invert direction so CW = positive
        return -yaw

    def calc_yaw(self):
        yaw = self._raw_yaw()

        # subtract offset
        yaw = yaw - self.zero_yaw

        # normalize to [-180, 180]
        return MPU6050Madgwick.normalize_angle(yaw)

    @classmethod
    def normalize_angle(cls, a):
        while a > 180:
            a -= 360
        while a < -180:
            a += 360
        return a

    def set_zero_level(self):
        # Set the current roll and pitch as zero
        for c in range(50):
            self.update()
            time.sleep_ms(20)
        self.zero_roll = self.calc_roll()
        self.zero_pitch = self.calc_pitch()

    def set_zero_yaw(self):
        # Set the current yaw as zero
        self.zero_yaw = self._raw_yaw()

    # ---------------------------
    # Main update: returns roll, pitch, yaw
    # ---------------------------
    def update(self):
        # Calculate dt
        now = time.ticks_ms()
        dt = time.ticks_diff(now, self.last_time) / 1000
        self.last_time = now

        # Clip dt to avoid instability / lag spikes
        if dt < self.dt_clip_min: dt = self.dt_clip_min
        if dt > self.dt_clip_max: dt = self.dt_clip_max

        ax, ay, az, gx, gy, gz = self._read_raw()
        self._madgwick_update_imu(ax, ay, az, gx, gy, gz, dt)

        return self.calc_roll(), self.calc_pitch(), self.calc_yaw()

