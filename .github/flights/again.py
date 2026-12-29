# short
"""A takeoff right after land and rtl have ended, and up to 1.5 s later. PX4 disarms 2 s after a landing, and a takeoff that starts just before that would be disarmed on the ground"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(2)).success)
for name, call, wait in (("land", v.land, 0), ("rtl", v.rtl, 0), ("land", v.land, 0.5), ("rtl", v.rtl, 1.0), ("land", v.land, 1.5)):
    t = time.time(); r = report(name, call(), t); check(name, r.success); log(f"      armed={px.armed} landed={px.landed}")
    time.sleep(wait); t = time.time(); r = report(f"takeoff right after {name} ({wait} s)", v.takeoff(2), t); check(f"takeoff right after {name} ({wait} s)", r.success, r.message)
    if not r.success: time.sleep(3); report("takeoff again", v.takeoff(2))
check("land", report("land", v.land()).success); px.until("disarmed", lambda: not px.armed, 15)
finish()
