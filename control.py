# control.py
import numpy as np

class PIDController:
    def __init__(self, kp, ki, kd, output_limits=(-1.0, 1.0)):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.min_limit, self.max_limit = output_limits
        
        self.integral = 0.0
        self.previous_error = 0.0

    def compute(self, error, dt):
        if dt <= 0.0:
            return 0.0
        
        # Proportional term
        p_term = self.kp * error
        
        # Integral term with anti-windup clamping
        self.integral += error * dt
        i_term = self.ki * self.integral
        
        # Derivative term
        derivative = (error - self.previous_error) / dt
        d_term = self.kd * derivative
        
        self.previous_error = error
        
        # Total output with limits
        output = np.clip(p_term + i_term + d_term, self.min_limit, self.max_limit)
        return output