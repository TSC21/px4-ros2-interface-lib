# short
# model: sihsim_airplane
"""The server does not start for a vehicle that cannot fly goto setpoints"""
from common import *

rclpy.init(); px = Px4(wait=False); server = Server(wait=False); t = time.time()
while server.alive() and time.time() - t < 40: time.sleep(0.2)
check("the server ends", not server.alive(), f"exit code {server.p.poll()}"); print(server.log()[-500:]); check("it says why", "not supported by the current vehicle type" in server.log())
finish()
