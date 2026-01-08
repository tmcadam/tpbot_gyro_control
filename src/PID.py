import utime

class HeadingController:

    def __init__(self, Kp=1.2, Ki=0.0, Kd=0.1, output_limits=(-100,100), motor_limits=(0,100)):
        """
        PID-based heading controller for a differential drive robot.

        Kp, Ki, Kd: PID gains
        output_limits: PID correction min/max
        motor_limits: allowable motor speeds min/max
        """
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.integral = 0
        self.prev_error = 0
        self.prev_time = None
        self.min_output, self.max_output = output_limits
        self.motor_min, self.motor_max = motor_limits

    def compute_correction(self, target_heading, current_heading):
        """
        Compute PID correction based on heading error.
        Returns a correction value to apply to wheel speeds.
        """
        now = utime.ticks_ms()
        dt = 0
        if self.prev_time is not None:
            dt = utime.ticks_diff(now, self.prev_time) / 1000  # convert ms to seconds
        self.prev_time = now

        # Compute heading error, wrap to [-180,180]
        error = (target_heading - current_heading + 180) % 360 - 180

        # Integral term
        if dt > 0:
            self.integral += error * dt

        # Derivative term
        derivative = 0
        if dt > 0:
            derivative = (error - self.prev_error) / dt

        # PID output
        output = self.Kp * error + self.Ki * self.integral + self.Kd * derivative

        # Clamp PID output
        if self.min_output is not None:
            output = max(self.min_output, output)
        if self.max_output is not None:
            output = min(self.max_output, output)

        self.prev_error = error
        return output

    def compute_wheel_speeds(self, base_speed, target_heading, current_heading):
        """
        Compute left/right wheel speeds based on base speed and heading error.
        Returns (left_speed, right_speed)
        """
        correction = self.compute_correction(target_heading, current_heading)
        left_speed = base_speed + correction
        right_speed = base_speed - correction

        # Clamp wheel speeds
        left_speed = max(self.motor_min, min(self.motor_max, left_speed))
        right_speed = max(self.motor_min, min(self.motor_max, right_speed))

        return round(left_speed), round(right_speed)
