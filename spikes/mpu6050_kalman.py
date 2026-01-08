from microbit import i2c, running_time
import math

# ---------- Kalman Filter ----------
class KalmanAngle:
    def __init__(self):
        self.Q_angle = 0.001
        self.Q_bias = 0.003
        self.R_measure = 0.03

        self.angle = 0.0
        self.bias = 0.0

        self.P = [[0.0, 0.0], [0.0, 0.0]]

    def get_angle(self, new_angle, new_rate, dt):
        rate = new_rate - self.bias
        self.angle += dt * rate

        self.P[0][0] += dt * (dt*self.P[1][1] - self.P[0][1] - self.P[1][0] + self.Q_angle)
        self.P[0][1] -= dt * self.P[1][1]
        self.P[1][0] -= dt * self.P[1][1]
        self.P[1][1] += self.Q_bias * dt

        y = new_angle - self.angle
        S = self.P[0][0] + self.R_measure
        K = [self.P[0][0]/S, self.P[1][0]/S]

        self.angle += K[0] * y
        self.bias  += K[1] * y

        P00_temp = self.P[0][0]
        P01_temp = self.P[0][1]

        self.P[0][0] -= K[0]*P00_temp
        self.P[0][1] -= K[0]*P01_temp
        self.P[1][0] -= K[1]*P00_temp
        self.P[1][1] -= K[1]*P01_temp

        return self.angle


def bytes_to_int16(b):
    val = b[0] << 8 | b[1]
    if val & 0x8000:  # negative number
        val -= 0x10000
    return val

# ---------- MPU6050 wrapper for micro:bit ----------
class MPU6050KalmanYaw:
    def __init__(self, addr=0x68):
        self.addr = addr

        # Wake up MPU6050 (write 0 to PWR_MGMT_1 register 0x6B)
        self.write_reg(0x6B, 0x00)

        self.kalmanX = KalmanAngle()
        self.kalmanY = KalmanAngle()

        self.last_time = running_time()
        self.yaw = 0.0

    # ---------- Low-level micro:bit I2C helpers ----------
    # Correct write
    def write_reg(self, reg, value):
        # i2c.write(addr, buf)
        i2c.write(self.addr, bytes([reg, value]))

    # Correct read
    def read_regs(self, reg, n):
        # First send register address
        i2c.write(self.addr, bytes([reg]))
        # Then read n bytes
        return i2c.read(self.addr, n)

    # ---------- Read raw accel/gyro ----------
    def read_raw(self):
        data = self.read_regs(0x3B, 14)
        ax = bytes_to_int16(data[0:2])
        ay = bytes_to_int16(data[2:4])
        az = bytes_to_int16(data[4:6])

        gx = bytes_to_int16(data[8:10])
        gy = bytes_to_int16(data[10:12])
        gz = bytes_to_int16(data[12:14])

        ax /= 16384
        ay /= 16384
        az /= 16384

        gx /= 131
        gy /= 131
        gz /= 131

        return ax, ay, az, gx, gy, gz

    # ---------- Get Kalman-filtered angles ----------
    def get_angles(self, gx_offset=0.0, gy_offset=0.0, gz_offset=0.0):
        ax, ay, az, gx, gy, gz = self.read_raw()

        # Apply offsets
        gx -= gx_offset
        gy -= gy_offset
        gz -= gz_offset

        # Accelerometer-based angles
        roll_acc  = math.atan2(ay, az) * 180 / math.pi
        pitch_acc = math.atan2(-ax, math.sqrt(ay*ay + az*az)) * 180 / math.pi

        # Time step
        now = running_time()
        dt = (now - self.last_time) / 1000
        self.last_time = now

        # Kalman filter roll/pitch
        roll  = self.kalmanX.get_angle(roll_acc, gx, dt)
        pitch = self.kalmanY.get_angle(pitch_acc, gy, dt)

        # Integrate gyro Z for yaw
        self.yaw += gz * dt

        return roll, pitch, self.yaw

# ---------- Example usage ----------
# mpu = MPU6050KalmanYaw()
# while True:
#     r, p, y = mpu.get_angles()
#     print("Roll: %.2f Pitch: %.2f Yaw: %.2f" % (r, p, y))
