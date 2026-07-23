import time
import math
from pymavlink import mavutil
from p_controller import ProportionalAltitudeController

# --------------------------------------------------------------------------------------
# CONSTANTS & MASKS
# --------------------------------------------------------------------------------------
MAVLINK_CMD_SIM_RESET = 31000

# Type mask 0 = do not ignore orientation quaternion or body rates
ATTITUDE_MASK_ENABLE_ALL = 0  

CONTROL_HZ = 250

class Controller:
    def __init__(self, sim_conn, data, system_boot_ms, **kwargs):
        self.sim_conn = sim_conn
        self.data = data
        self.system_boot_ms = system_boot_ms
        self.is_armed = False
        
        # Track start time for the 10-second stabilization delay
        self.race_start_time = None
        
        # Target coordinates: X = Forward, Y = Left/Right, Z = Altitude
        self.target_x = 0.0
        self.target_y = 0.0
        self.target_z = 2.0

        # State variable for blocking flight path based on pixel density
        self.is_path_blocked = False
        
        self.p_controller = ProportionalAltitudeController(
            data=data, 
            kp_z=0.15, 
            hover_thrust=0.50, 
            **kwargs
        )

    def arm(self):
        now_ms = int(time.time() * 1000)

        # 1. Idle thrust to engage vehicle motor physics
        IDLE_THRUST = 0.05 
        
        self.sim_conn.mav.set_attitude_target_send(
            now_ms - self.system_boot_ms,
            self.sim_conn.target_system,
            self.sim_conn.target_component,
            ATTITUDE_MASK_ENABLE_ALL,
            [1, 0, 0, 0],
            0.0, 0.0, 0.0,
            IDLE_THRUST
        )
        time.sleep(0.05)

        # 2. Send MAVLink ARM command
        self.sim_conn.mav.command_long_send(
            self.sim_conn.target_system,
            self.sim_conn.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1,  # 1 = arm
            0, 0, 0, 0, 0, 0
        )
        
        time.sleep(0.1)
        self.is_armed = True

    def euler_to_quaternion(self, roll, pitch, yaw):
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        q0 = cr * cp * cy + sr * sp * sy
        q1 = sr * cp * cy - cr * sp * sy
        q2 = cr * sp * cy + sr * cp * sy
        q3 = cr * cp * sy - sr * sp * cy
        return [q0, q1, q2, q3]

    def update(self):
        if not self.is_armed:
            return

        curr_x = self.data.get("pos_x", 0.0)
        curr_y = self.data.get("pos_y", 0.0)
        curr_z = self.data.get("altitude", 0.0)

        race_started = self.data.get("race_started", False)

        if race_started:
            now = time.time()
            if self.race_start_time is None:
                self.race_start_time = now

            elapsed_race_time = now - self.race_start_time

            # -------------------------------------------------------------
            # AUTONOMOUS NAVIGATION (Starts after 10-second delay)
            # -------------------------------------------------------------
            Z_STEP = 0.02
            if elapsed_race_time > 10.0:
                # Read pixel count from shared telemetry/vision dictionary
                orange_pixels = self.data.get("orange_pixel_count", 0)

                # --- HYSTERESIS BLOCKING LOGIC ---
                if orange_pixels >= 6000:
                    self.is_path_blocked = True
                elif orange_pixels < 6000:
                    self.is_path_blocked = False

                self.p_controller.target_vx = -2.0
                
                if self.is_path_blocked:
                    # Halt horizontal/forward movement while holding position & altitude
                    Z_STEP = 0.0002
                else:
                    Z_STEP = 0.02

            # 1. Forward Motion: Set velocity target directly (m/s)

            # 2. Vision Guidance (Y and Z Alignment)
            med_x = self.data.get("orange_med_x")
            med_y = self.data.get("orange_med_y")

            if med_x is not None and med_y is not None:
                IMG_CENTER_X = 320.0    
                IMG_CENTER_Y = 290.0
                DEADZONE_PX = 20.0     # Deadzone buffer

                # Horizontal Alignment (adjusts target_vy velocity setpoint)
                if med_x > (IMG_CENTER_X + 2*DEADZONE_PX):
                    self.p_controller.target_vy = -0.6   # Drift right
                elif med_x < (IMG_CENTER_X - 2*DEADZONE_PX):
                    self.p_controller.target_vy = 0.6    # Drift left
                elif med_x > (IMG_CENTER_X + DEADZONE_PX):
                    self.p_controller.target_vy = -0.3   # Drift right
                elif med_x < (IMG_CENTER_X - DEADZONE_PX):
                    self.p_controller.target_vy = 0.3    # Drift left
                else:
                    self.p_controller.target_vy = 0.0    # Centered horizontally

                # Vertical Alignment (adjusts target_z position setpoint)
                if med_y > (IMG_CENTER_Y + DEADZONE_PX):
                    self.target_z -= Z_STEP  # Gate is low -> lower altitude
                elif med_y < (IMG_CENTER_Y - DEADZONE_PX):
                    self.target_z += Z_STEP  # Gate is high -> raise altitude
            else:
                # Hold position/hover during stabilization period
                self.p_controller.target_vx = 0.0
                self.p_controller.target_vy = 0.0

            # Pass target position (Z is used for position PID, X and Y use velocity PIDs)
            target_pos = (0.0, 0.0, self.target_z)
            current_pos = (curr_x, curr_y, curr_z)

            outputs = self.p_controller.compute(current_pos, target_pos)
            
            thrust_cmd = outputs["thrust"]
            pitch_cmd = outputs["pitch"]
            roll_cmd = outputs["roll"]
            yaw_cmd = outputs["yaw"]
            yaw_rate_cmd = outputs["yaw_rate"]

            q = self.euler_to_quaternion(roll_cmd, pitch_cmd, yaw_cmd)
        else:
            thrust_cmd = 0.05
            yaw_rate_cmd = 0.0
            q = [1, 0, 0, 0]

        # Dispatch attitude command over MAVLink
        now_ms = int(time.time() * 1000)
        self.sim_conn.mav.set_attitude_target_send(
            now_ms - self.system_boot_ms,
            self.sim_conn.target_system,
            self.sim_conn.target_component,
            ATTITUDE_MASK_ENABLE_ALL,
            q,
            0.0,
            0.0,
            yaw_rate_cmd,
            thrust_cmd
        )

        time.sleep(1.0 / CONTROL_HZ)

    def send_sim_reset_command(self):
        self.sim_conn.mav.command_long_send(
            self.sim_conn.target_system,
            self.sim_conn.target_component,
            MAVLINK_CMD_SIM_RESET,
            0,
            0, 0, 0, 0, 0, 0, 0
        )