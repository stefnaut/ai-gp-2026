import time

class ProportionalAltitudeController:
    def __init__(self, data, kp=0.15, ki=0.01, kd=0.05, hover_thrust=0.30):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.hover_thrust = hover_thrust
        self.data = data

        # State variables for Integral and Derivative calculation
        self.integral = 0.0
        self.last_error = 0.0
        self.last_time = None

    def compute(self, current_z, target_z=0.0):
        current_time = time.time()
        
        # Calculate time step dt
        if self.last_time is None:
            dt = 0.004  # Default baseline for ~250 Hz loop
        else:
            dt = current_time - self.last_time
        
        # Avoid division by zero or huge jumps if loop stalls
        if dt <= 0.0:
            dt = 0.004
            
        self.last_time = current_time

        # 1. Error calculation (NED frame: negative Z is higher altitude)
        error = target_z - current_z

        # 2. Proportional term
        p_term = self.kp * error

        # 3. Integral term (accumulates error over time to eliminate steady-state offset)
        self.integral += error * dt
        
        # Anti-windup: Clamp integral accumulation to prevent overshoot
        integral_max = 0.2
        self.integral = max(-integral_max, min(integral_max, self.integral))
        i_term = self.ki * self.integral

        # 4. Derivative term (dampens oscillation/vibration by measuring rate of error change)
        derivative = (error - self.last_error) / dt
        d_term = self.kd * derivative
        self.last_error = error

        # 5. Total PID output added to hover base thrust
        raw_thrust = self.hover_thrust + p_term + i_term + d_term

        # Clamp thrust to valid range [0.0, 1.0] for MAVLink
        thrust = max(0.0, min(1.0, raw_thrust))

        # Update telemetry dashboard safely
        tld = self.data.get("tld") if isinstance(self.data, dict) else None
        if tld:
            tld.update("thrust", f"{thrust:.2f}", "The thrust value is :")
            tld.update("p_out", f"{p_term:.3f}", "P-Term:")
            tld.update("i_out", f"{i_term:.3f}", "I-Term:")
            tld.update("d_out", f"{d_term:.3f}", "D-Term:")

        return thrust