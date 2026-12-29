# params: COM_DISARM_LAND=0.1
"""land and rtl with the shortest time between the landing and the disarm"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1); px4("param show COM_DISARM_LAND")
for i in range(10):
    for name, call in (("land", v.land), ("rtl", v.rtl)):
        check("takeoff", v.takeoff(1.5).wait().success); a = call(); r = a.wait(); t = time.time(); disarmed = not px.armed
        log(f"{i + 1}: {name}: {tuple(r)}, already disarmed: {disarmed}"); check(name, ended(r, "Success")); px.until("disarmed", lambda: not px.armed, 10); time.sleep(1)
finish()
