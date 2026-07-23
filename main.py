#
# Sample Python client for the AI GP controller
#

import time
from telemetry import TelemetryDashboard
from setup import setup_components


# Telemetry Dashboard
tld = TelemetryDashboard("AI GRAND PRIX")

# Modify these properties if you want to run the server remotely for example
SIM_SERVER_UDP_IP = "127.0.0.1"
SIM_SERVER_UDP_PORT = 14550

# time since sim started ms
system_boot_ms = int(time.time() * 1000)

# arbitrary shared data between the various components
shared_data = {}

shared_data['tld'] = tld
shared_data['race_started'] = False

# setup components
components = setup_components(shared_data, system_boot_ms, SIM_SERVER_UDP_IP, SIM_SERVER_UDP_PORT)
controller = components['controller']
ts_loop = components['ts_loop']
mavlink_rx = components['mavlink_rx']
vision_rx = components['vision_rx']

print("Arming drone...", flush=True)
controller.arm()
print("Starting control loop...", flush=True)
is_running = True
frame = 0
while is_running:
    controller.update()
    # Get the latest altitude reading from shared_data
    altitude = shared_data.get("altitude", 0.0)
    vel_x = shared_data.get("vel_x", -1.0)  # Forward / Backward velocity (m/s)
    vel_y = shared_data.get("vel_y", -1.0)  # Right / Left velocity (m/s)

    pos_x = shared_data.get("pos_x", -1.0) 
    pos_y = shared_data.get("pos_y", -1.0) 

    # Print current altitude to the terminal (\r updates the line in-place)
    tld.update("altitude",f"{altitude:.2f}","Current Altitude:")
    tld.update("x",f"{pos_x:.2f}","Current X Position:")
    tld.update("y",f"{pos_y:.2f}","Current Y Position:")
    tld.update("#fr",frame,"Frame Number:")
    tld.update("vel_x", f"{vel_x:.2f} m/s", "Vel X (Forward):")
    tld.update("vel_y", f"{vel_y:.2f} m/s", "Vel Y (Right)  :")
    time.sleep(0.01)  # Throttle terminal output rate (~20 Hz)
    frame+=1
# exit
ts_loop.get_thread_for_join().join(timeout=1.0)
mavlink_rx.get_thread_for_join().join(timeout=1.0)
vision_rx.get_thread_for_join().join(timeout=1.0)

print("Client exited!", flush=True)
