# short
"""In the first 0.2 s after a takeoff was accepted, before the motors start: the pilot takes over, or another goal comes"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); early = 0
for i in range(8):
    pilot("mode auto:loiter"); time.sleep(1); pilot("mode ext1"); px.until("in charge", lambda: px.s.executor_in_charge == 1, 3); time.sleep(0.5); n = len(px.history)
    a = v.takeoff(5); wait = min(0.05 * (i % 4), 0.1); time.sleep(wait); pilot("mode auto:loiter"); r = a.wait(); time.sleep(1.5); up = any(h[1] for h in px.history[n:]); early += not up
    log(f"  the pilot leaves {wait:.2f} s after the takeoff was accepted: {tuple(r)}, armed in between: {up}, now armed={px.armed} {px.mode}"); check("the pilot has it", ended(r, "The pilot switched the mode")); check("the motors have not started", not up); check("nothing flies", px.landed and px.mode == "AUTO_LOITER", px.mode)
    if px.armed: pilot("disarm"); time.sleep(1)
log(f"      {early} of 8 without the motors")
pilot("mode ext1"); time.sleep(1); z = px.p.z
for i in range(4):
    a, b = v.takeoff(6), v.takeoff(2.5); ra, rb = a.wait(), b.wait(); time.sleep(3); h = z - px.p.z; log(f"  two takeoffs in a row: {tuple(ra)}, {tuple(rb)}, height {h:.2f} m"); check("the second one replaces the first", ended(ra, "Replaced by a new goal") and rb.success and abs(h - 2.5) < 0.6, f"{h:.2f} m")
    check("land", v.land().wait().success); time.sleep(1)
finish()
