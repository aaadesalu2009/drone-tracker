"""
PID controller class with integral windup protection and output saturation limits.
"""
import time

class PIDController:
    """
    A standard Proportional-Integral-Derivative (PID) controller.
    Used to calculate control variables (e.g. velocities) based on visual error signals.
    """
    def __init__(self, kp: float, ki: float, kd: float, max_limit: float = None):
        """
        Initializes the PID controller.
        
        Args:
            kp: Proportional gain
            ki: Integral gain
            kd: Derivative gain
            max_limit: Maximum absolute value allowed for the control output (symmetrical clamp)
        """
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_limit = max_limit
        
        self.prev_error = 0.0
        self.integral = 0.0
        self.prev_time = None
        
    def reset(self):
        """
        Resets the internal state of the PID controller (prev_error, integral, and timer).
        Call this when tracking is lost or reset to prevent windup/sudden jumps.
        """
        self.prev_error = 0.0
        self.integral = 0.0
        self.prev_time = None
        
    def update(self, error: float, dt: float) -> float:
        """
        Computes the PID control output based on the current error and time step (dt).
        
        Args:
            error: The current tracking error (target_pos - center_pos)
            dt: Time difference since last update in seconds
            
        Returns:
            The computed control output, clamped to output limits if defined.
        """
        if dt <= 0.0:
            return 0.0
            
        # 1. Proportional term
        p_term = self.kp * error
        
        # 2. Integral term (with windup protection)
        self.integral += error * dt
        i_term = self.ki * self.integral
        
        # Clamp integral term to prevent runaway windup
        if self.max_limit is not None:
            max_i = self.max_limit
            if i_term > max_i:
                self.integral = max_i / self.ki if self.ki > 0 else 0.0
                i_term = max_i
            elif i_term < -max_i:
                self.integral = -max_i / self.ki if self.ki > 0 else 0.0
                i_term = -max_i
                
        # 3. Derivative term
        derivative = (error - self.prev_error) / dt
        d_term = self.kd * derivative
        
        # 4. Total Output
        output = p_term + i_term + d_term
        
        # Save error for next derivative step
        self.prev_error = error
        
        # Apply output clamping (saturation)
        if self.max_limit is not None:
            if output > self.max_limit:
                output = self.max_limit
            elif output < -self.max_limit:
                output = -self.max_limit
                
        return output
