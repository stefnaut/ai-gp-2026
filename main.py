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

    # Print current altitude to the terminal (\r updates the line in-place)
    tld.update("altitude",altitude,"Current Altitude:")
    tld.update("#fr",frame,"Frame Number:")
    time.sleep(0.05)  # Throttle terminal output rate (~20 Hz)
    frame+=1
# exit
ts_loop.get_thread_for_join().join(timeout=1.0)
mavlink_rx.get_thread_for_join().join(timeout=1.0)
vision_rx.get_thread_for_join().join(timeout=1.0)

print("Client exited!", flush=True)
