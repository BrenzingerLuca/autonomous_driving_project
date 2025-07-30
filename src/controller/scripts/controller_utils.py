#!/usr/bin/env python3

class PIDController:
    def __init__(self, Kp, Ki, Kd, dt, output_limits=(None, None)):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.dt = dt
        self.integral = 0.0
        self.prev_error = 0.0
        self.min_output, self.max_output = output_limits

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0

    def compute(self, error):
        derivative = (error - self.prev_error) / self.dt
        output = self.Kp * error + self.Ki * self.integral + self.Kd * derivative

        # Pre-saturation output
        pre_sat_output = output

        # Apply output limits
        if self.max_output is not None:
            output = min(output, self.max_output)
        if self.min_output is not None:
            output = max(output, self.min_output)

        # Anti-windup: only integrate if not saturated
        if output == pre_sat_output or (output == self.max_output and error < 0) or (output == self.min_output and error > 0):
            self.integral += error * self.dt

        self.prev_error = error
        return output