import time
import math
import csv

class ProportionalAltitudeController:
    def __init__(self, data, 
                 kp_z=0.20, ki_z=0.01, kd_z=0.08, hover_thrust=0.30,
                 # Velocity X (Pitch) PID gains
                 kp_vx=0.05, ki_vx=0.005, kd_vx=0.02,
                 # Velocity Y (Roll) PID gains
                 kp_vy=0.05, ki_vy=0.005, kd_vy=0.02,
                 # Target velocities
                 target_vx=0.0, target_vy=0.0,
                 max_tilt_rad=0.15, # Safety tilt limit (~8.6 degrees)
                 log_filename="drone_telemetry_log.csv",
                 **kwargs):
        self.data = data
        self.hover_thrust = hover_thrust

        # Altitude gains
        self.kp_z, self.ki_z, self.kd_z = kp_z, ki_z, kd_z
        
        # Velocity X (Pitch) gains
        self.kp_vx, self.ki_vx, self.kd_vx = kp_vx, ki_vx, kd_vx

        # Velocity Y (Roll) gains
        self.kp_vy, self.ki_vy, self.kd_vy = kp_vy, ki_vy, kd_vy

        # Target setpoints
        self.target_vx = target_vx
        self.target_vy = target_vy
        self.max_tilt_rad = max_tilt_rad

        # Altitude PID tracking state
        self.integral_z = 0.0
        self.last_error_z = 0.0
        self.d_z_filt = 0.0

        # Velocity X PID state
        self.integral_vx = 0.0
        self.last_error_vx = 0.0
        self.d_vx_filt = 0.0

        # Velocity Y PID state
        self.integral_vy = 0.0
        self.last_error_vy = 0.0
        self.d_vy_filt = 0.0

        # Position derivative fallback tracking
        self.last_x = None
        self.last_y = None
        self.vx_filt = 0.0
        self.vy_filt = 0.0

        self.last_time = None
        self.start_time = None

        # --- LOGGING SETUP ---
        self.log_filename = log_filename
        self.init_log_file()

    def init_log_file(self):
        headers = [
            "timestamp", "dt", "elapsed_sec",
            "curr_x", "curr_y", "curr_z", "yaw_deg",
            "vx", "vy", "vz",
            "thrust_cmd", "pitch_cmd_rad", "roll_cmd_rad", 
            "yaw_rate_cmd_rad", "yaw_cmd_rad"
        ]
        try:
            with open(self.log_filename, mode="w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(headers)
        except Exception as e:
            print(f"[Logging Warning] Could not initialize CSV file: {e}")

    def log_data(self, row_data):
        try:
            with open(self.log_filename, mode="a", newline="") as f:
                writer = csv.writer(f)
                writer.writerow(row_data)
        except Exception:
            pass

    def compute(self, current_pos, target_pos=(0.0, 0.0, 0.0), yaw=0.0):
        tld = self.data.get("tld") if isinstance(self.data, dict) else None
        current_time = time.time()

        if self.start_time is None:
            self.start_time = current_time

        elapsed = current_time - self.start_time

        if self.last_time is None:
            dt = 0.004
        else:
            dt = current_time - self.last_time
        
        if dt <= 0.0 or dt > 0.1:
            dt = 0.004
            
        self.last_time = current_time

        # Unpack position
        if len(current_pos) >= 4:
            curr_x, curr_y, curr_z, yaw = current_pos[:4]
        else:
            curr_x, curr_y, curr_z = current_pos

        targ_x, targ_y, targ_z = target_pos[:3]
        yaw_rad = math.radians(yaw) if abs(yaw) > (2 * math.pi) else yaw

        # --- 1. FETCH OR DERIVE VELOCITIES ---
        raw_vx = self.data.get("vel_x", 0.0)
        raw_vy = self.data.get("vel_y", 0.0)

        # Fallback: calculate velocity from positions if telemetry reads 0.0
        if self.last_x is not None and raw_vx == 0.0:
            calc_vx = (curr_x - self.last_x) / dt
            if abs(calc_vx) < 30.0:
                self.vx_filt = 0.25 * calc_vx + 0.75 * self.vx_filt
                vx_active = self.vx_filt
            else:
                vx_active = self.vx_filt
        else:
            vx_active = raw_vx

        if self.last_y is not None and raw_vy == 0.0:
            calc_vy = (curr_y - self.last_y) / dt
            if abs(calc_vy) < 30.0:
                self.vy_filt = 0.25 * calc_vy + 0.75 * self.vy_filt
                vy_active = self.vy_filt
            else:
                vy_active = self.vy_filt
        else:
            vy_active = raw_vy

        self.last_x = curr_x
        self.last_y = curr_y

        # Body-frame velocity components
        v_forward = vx_active * math.cos(yaw_rad) + vy_active * math.sin(yaw_rad)
        v_right = -vx_active * math.sin(yaw_rad) + vy_active * math.cos(yaw_rad)

        # --- 2. ALTITUDE PID CONTROL (Z-axis) ---
        error_z = targ_z - curr_z
        p_z = self.kp_z * error_z

        self.integral_z = max(-0.1, min(0.1, self.integral_z + error_z * dt))
        i_z = self.ki_z * self.integral_z

        raw_d_z = (error_z - self.last_error_z) / dt
        self.d_z_filt = 0.15 * raw_d_z + 0.85 * self.d_z_filt
        d_z = self.kd_z * self.d_z_filt
        self.last_error_z = error_z

        raw_thrust = self.hover_thrust + p_z + i_z + d_z
        thrust = max(0.0, min(1.0, raw_thrust))

        # --- 3. VELOCITY X PID CONTROL (Pitch) ---
        error_vx = self.target_vx - v_forward

        p_vx = self.kp_vx * error_vx
        self.integral_vx = max(-0.1, min(0.1, self.integral_vx + error_vx * dt))
        i_vx = self.ki_vx * self.integral_vx

        raw_d_vx = (error_vx - self.last_error_vx) / dt
        self.d_vx_filt = 0.20 * raw_d_vx + 0.80 * self.d_vx_filt
        d_vx = self.kd_vx * self.d_vx_filt
        self.last_error_vx = error_vx

        raw_pitch = p_vx + i_vx + d_vx
        pitch_cmd = max(-self.max_tilt_rad, min(self.max_tilt_rad, raw_pitch))

        # --- 4. VELOCITY Y PID CONTROL (Roll) ---
        error_vy = self.target_vy - v_right

        p_vy = self.kp_vy * error_vy
        self.integral_vy = max(-0.1, min(0.1, self.integral_vy + error_vy * dt))
        i_vy = self.ki_vy * self.integral_vy

        raw_d_vy = (error_vy - self.last_error_vy) / dt
        self.d_vy_filt = 0.20 * raw_d_vy + 0.80 * self.d_vy_filt
        d_vy = self.kd_vy * self.d_vy_filt
        self.last_error_vy = error_vy

        raw_roll = p_vy + i_vy + d_vy
        roll_cmd = max(-self.max_tilt_rad, min(self.max_tilt_rad, raw_roll))

        # --- 5. YAW CONTROL ---
        target_yaw_rad = 0.0
        yaw_rate_cmd = 0.0

        if tld:
            tld.update("thrust", f"{thrust:.2f}", "Thrust:")
            tld.update("pitch", f"{math.degrees(pitch_cmd):.1f} deg", "Pitch Cmd:")
            tld.update("roll", f"{math.degrees(roll_cmd):.1f} deg", "Roll Cmd:")

        # Save telemetry log
        self.log_data([
            f"{current_time:.4f}", f"{dt:.4f}", f"{elapsed:.2f}",
            f"{curr_x:.3f}", f"{curr_y:.3f}", f"{curr_z:.3f}", f"{math.degrees(yaw_rad):.1f}",
            f"{vx_active:.3f}", f"{vy_active:.3f}", "0.000",
            f"{thrust:.3f}", f"{pitch_cmd:.4f}", f"{roll_cmd:.4f}",
            "0.0000", "0.0000"
        ])

        return {
            "thrust": thrust,
            "pitch": pitch_cmd,
            "roll": roll_cmd,
            "yaw": target_yaw_rad,
            "yaw_deg": 0.0,
            "yaw_rate": yaw_rate_cmd
        }


class Controller:
    """Wrapper expected by setup.py."""
    def __init__(self, sim_conn, shared_data, system_boot_ms, **kwargs):
        self.sim_conn = sim_conn
        self.shared_data = shared_data
        self.system_boot_ms = system_boot_ms
        self.p_controller = ProportionalAltitudeController(
            data=shared_data,
            kp_vx=kwargs.get("kp_vx", 0.05),
            ki_vx=kwargs.get("ki_vx", 0.005),
            kd_vx=kwargs.get("kd_vx", 0.02),
            kp_vy=kwargs.get("kp_vy", 0.05),
            ki_vy=kwargs.get("ki_vy", 0.005),
            kd_vy=kwargs.get("kd_vy", 0.02),
            target_vx=kwargs.get("target_vx", 0.0),
            target_vy=kwargs.get("target_vy", 0.0),
            **kwargs
        )

    def compute(self, current_pos, target_pos=(0.0, 0.0, 0.0), yaw=0.0):
        return self.p_controller.compute(current_pos, target_pos, yaw)