# short
# params: COM_DISARM_LAND=-1
"""PX4 does not disarm by itself after a landing"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(2)).success)
for name, call in (("land", v.land), ("rtl", v.rtl)):
    a = call(); px.until("landed", lambda: px.landed, 60); t = time.time(); px.until("ended", a.done, 20, quiet=True); s = time.time() - t; check(f"{name} ends about 10 s after the landing", a.done() and a.wait().success and a.wait().message == "Landed, the motors still run" and px.armed and 8 < s < 12, f"{s:.1f} s, {tuple(a.wait()) if a.done() else 'still runs'}")
    r = report(f"takeoff after {name}", v.takeoff(2)); check("takeoff again", r.success, r.message)
a = v.land(); px.until("ended", a.done, 60, quiet=True); pilot("disarm"); px.until("disarmed", lambda: not px.armed, 5)
finish()
