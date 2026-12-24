class PIDController:
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral = 0
        self.previous_error = 0

    def calculate(self, setpoint, measured_value, dt):
        error = setpoint - measured_value
        self.integral += error * dt
        derivative = (error - self.previous_error) / dt
        self.previous_error = error
        return (
            self.kp * error
            + self.ki * self.integral
            + self.kd * derivative
        )
        
    def calculate_with_limit(self, setpoint, measured_value, dt, output_limit=100.0):
        if dt <= 0 or output_limit <= 0:
            raise ValueError("dt and output_limit must be positive")

        error = setpoint - measured_value
        candidate_integral = self.integral + error * dt
        derivative = (error - self.previous_error) / dt

        raw_output = (
            self.kp * error
            + self.ki * candidate_integral
            + self.kd * derivative
        )
        output = max(-output_limit, min(output_limit, raw_output))

        # Jangan tambah integral jika itu mendorong output makin jenuh.
        if (
            raw_output == output
            or (raw_output > output_limit and error < 0)
            or (raw_output < -output_limit and error > 0)
        ):
            self.integral = candidate_integral

        self.previous_error = error
        return output
