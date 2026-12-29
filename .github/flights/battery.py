# short
# params: SIM_BAT_DRAIN=60 SIM_BAT_MIN_PCT=4 COM_LOW_BAT_ACT=3 COM_FAIL_ACT_T=1 RTL_RETURN_ALT=12
"""The battery gets low during go_to: PX4 returns and lands by its failsafe, as in every mode"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(5)).success); i = 0
while not px.s.failsafe and i < 40: a = v.go_to(20 + 10 * (i % 2), 0, 5); i += 1; t = time.time(); px.until("", lambda: a.done() or px.s.failsafe, 20, quiet=True)
r = report("the call", a); check("the failsafe of the battery ends the call", r.reason in (1, 5, 8) and px.s.failsafe, f"{r.message}, {px.mode}"); modes = lambda: {h[2] for h in px.history}; check("PX4 returns or lands", px.until("Return or Land", lambda: px.mode in ("AUTO_RTL", "AUTO_LAND"), 10), px.mode); px.until("landed and disarmed", lambda: not px.armed, 120); r = v.takeoff(3).wait(); time.sleep(1); check("no program can start the motors after it", not r.success and not px.armed, r.message); finish()
