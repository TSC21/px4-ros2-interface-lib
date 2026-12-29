# short
# params: COM_DISARM_LAND=-1
"""PX4 does not disarm by itself after a landing"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(2)).success)
for name, call in (("land", v.land), ("rtl", v.rtl)):
    a = call(); px.until("landed", lambda: px.landed, 60); t = time.time(); r = report(name, a, t); check(name, r.success and px.armed and 8 < time.time() - t < 12)
    r = report(f"takeoff after {name}", v.takeoff(2)); check("takeoff again", r.success, r.message)
v.land().wait(); pilot("disarm"); px.until("disarmed", lambda: not px.armed, 5)
finish()
