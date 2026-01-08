import random
import utime
from microbit import *
from time import sleep_us
from machine import time_pulse_us

from PID import HeadingController
from mpu6050 import MPU6050Madgwick
from common import Task

TPbot_ADDR = 0x10

class TPBOT(object):

    def __init__(self):
        i2c.init()
        self.__direction = 0
        self.__pinL = pin13
        self.__pinR = pin14
        self.__pinL.set_pull(self.__pinL.NO_PULL)
        self.__pinR.set_pull(self.__pinR.NO_PULL)
        self.__pin_t = pin16
        self.__pin_e = pin15
        self.__mpu = MPU6050Madgwick()
        self.__heading_controller = HeadingController(Kp=8.0, Ki=0.0, Kd=0.2, output_limits=(-50,50), motor_limits=(0,100))

        self.target_heading = 0
        self.base_speed = 0

        self.roll = 0
        self.pitch = 0
        self.yaw = 0

        self.tasks = []
        self.tasks.append(Task(self.update_mpu, interval_ms=20))

    def tick(self):
        for task in self.tasks:
            if task.should_run():
                if task.run():
                    self.tasks.remove(task)


    def heading_handler(self):

        left_speed, right_speed = self.__heading_controller.compute_wheel_speeds(
            self.base_speed, self.target_heading, self.yaw
        )
        self.set_motors_speed(left_speed, right_speed)
        return False

    def heading(self, target_heading: int, speed: int = 30):

        for task in self.tasks: # remove existing heading tasks
            if task.name == "heading_task":
                self.tasks.remove(task)

        self.target_heading = target_heading
        self.base_speed = speed

        self.tasks.append(Task(self.heading_handler, interval_ms=20, run_once=False, name="heading_task"))


    def heading_stop(self):
        for task in self.tasks: # remove existing heading tasks
            if task.name == "heading_task":
                self.tasks.remove(task)
        self.set_motors_speed(0,0)


    def turn_handler(self, turn_data):
        '''
        This runs in the main task loop until the turn is complete.
        '''
        # make the wheel going backwards slightly stronger than the forward wheel

        # slow the robot when close to target
        # proportional turn controller
        target, base_speed, start_time = turn_data
        error = target - self.yaw
        abs_error = abs(error)

        # within tolerance -> stop
        TOLERANCE_DEG = 6
        if abs_error <= TOLERANCE_DEG:
            # stop the motors
            self.set_motors_speed(0, 0)
            # print the time taken to turn
            turn_time = utime.ticks_diff(utime.ticks_ms(), start_time)
            print("Turned Right" if target > 0 else "Turned Left", "in", turn_time, "ms")
            # return True to remove task
            return True

        # scale speed proportionally to remaining error relative to original target
        # avoid division by zero when target is very small
        denom = max(abs(target), 1)
        progress = abs_error / denom  # 1.0 at start, -> 0.0 when close
        p_speed = int(progress * base_speed)

        # enforce a minimum speed so the robot actually moves, and clamp to base_speed
        MIN_SPEED = 20
        if p_speed < MIN_SPEED:
            p_speed = MIN_SPEED
        if p_speed > abs(base_speed):
            p_speed = abs(base_speed)

        # apply direction based on sign of error
        if error > 0:
            self.set_motors_speed(p_speed, -p_speed)
        else:
            self.set_motors_speed(-p_speed, p_speed)
        return False


    def turn(self, angle: int, speed: int = 30):
        self.zero_yaw()

        for task in self.tasks: # remove existing turn tasks
            if task.name == "turn_task":
                self.tasks.remove(task)

        if angle > 0:
            print("Turning Right")
            self.set_motors_speed(speed, -speed)
        else:
            print("Turning Left")
            self.set_motors_speed(-speed, speed)

        self.tasks.append(Task(self.turn_handler, interval_ms=25, arg=(angle, speed, utime.ticks_ms()), run_once=False, name="turn_task"))

    def calibrate_gyro(self):
        display.scroll("CAL", wait=False, loop=True)
        self.__mpu.calibrate_gyro()
        self.__mpu.set_zero_level()
        display.show(Image.YES)
        self.tasks.append(Task(display.clear, interval_ms=1000, run_once=True))

    def update_mpu(self):
        self.roll, self.pitch, self.yaw = self.__mpu.update()
        return False

    def zero_yaw(self):
        self.__mpu.set_zero_yaw()

    def set_motors_speed(self, left_wheel_speed: int, right_wheel_speed: int):

        if left_wheel_speed > 100 or left_wheel_speed < -100:
            raise ValueError('speed error,-100~100')
        if right_wheel_speed > 100 or right_wheel_speed < -100:
            raise ValueError('speed error,-100~100')
        self.__direction = 0x00 if left_wheel_speed > 0 else 0x01
        self.__direction = self.__direction if right_wheel_speed > 0 else self.__direction + 2
        left_wheel_speed = left_wheel_speed if left_wheel_speed > 0 else left_wheel_speed * -1
        right_wheel_speed = right_wheel_speed if right_wheel_speed > 0 else right_wheel_speed * -1
        i2c.write(TPbot_ADDR, bytearray(
            [0x01, left_wheel_speed, right_wheel_speed, self.__direction]))

    def set_car_light(self, R: int, G: int, B: int):

        if R > 255 or G > 255 or B > 255:
            raise ValueError('RGB is error')
        i2c.write(TPbot_ADDR, bytearray([0x20, R, G, B]))

    def set_car_light_random(self):
        R = random.randint(0,255)
        G = random.randint(0,255)
        B = random.randint(0,255)
        self.set_car_light(R,G,B)

    def get_distance(self, unit: int = 0):

        self.__pin_e.read_digital()
        self.__pin_t.write_digital(1)
        sleep_us(10)
        self.__pin_t.write_digital(0)
        ts = time_pulse_us(self.__pin_e, 1, 25000)

        distance = ts * 9 / 6 / 58
        if unit == 0:
            return distance
        elif unit == 1:
            return distance / 254

    def get_tracking(self):

        if self.__pinL.read_digital() == 1 and self.__pinR.read_digital() == 1:
            return 00
        elif self.__pinL.read_digital() == 0 and self.__pinR.read_digital() == 1:
            return 10
        elif self.__pinL.read_digital() == 1 and self.__pinR.read_digital() == 0:
            return 1
        elif self.__pinL.read_digital() == 0 and self.__pinR.read_digital() == 0:
            return 11
        else:
            print("Unknown ERROR")

    def set_servo(self, servo, angle):

        if servo > 4 or servo <= 0:
            raise ValueError('select servo error')
        servo = servo - 1
        if angle > 180 or angle < 0:
            raise ValueError('angle error,0~180')
        i2c.write(TPbot_ADDR, bytearray([0x10 + servo, angle, 0, 0]))
