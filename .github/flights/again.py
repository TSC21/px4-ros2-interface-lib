# short
"""A takeoff right after land and rtl have ended, while PX4 has not disarmed yet"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(2)).success)
for name, call in (("land", v.land), ("rtl", v.rtl), ("land", v.land)):
    t = time.time(); r = report(name, call(), t); check(name, r.success); log(f"      armed={px.armed} landed={px.landed}")
    t = time.time(); r = report(f"takeoff right after {name}", v.takeoff(2), t); check(f"takeoff right after {name}", r.success, r.message)
    if not r.success: time.sleep(3); report("takeoff again", v.takeoff(2))
check("land", report("land", v.land()).success); px.until("disarmed", lambda: not px.armed, 15)
finish()
