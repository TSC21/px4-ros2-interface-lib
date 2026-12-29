# short
"""The pilot takes over and gives the control back"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node)
pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(5)).success); time.sleep(1)
for name, call in (("go_to", lambda: v.go_to(50, 0, 6)), ("land", v.land), ("takeoff", lambda: v.takeoff(10)), ("rtl", v.rtl)):
    a = call(); time.sleep(2.5); t = time.time(); pilot("mode auto:loiter"); r = report(f"{name}, the pilot selects Hold", a, t); check("the pilot has it", ended(r, "The pilot switched the mode")); check("PX4 in Hold", px.until("Hold", lambda: px.mode == "AUTO_LOITER", 2))
    r = report("go_to while the pilot flies", v.go_to(0, 0, 5)); check("refused", ended(r, NOT_ACTIVE)); time.sleep(2)
    p = px.pos; pilot("mode ext1"); px.until("in charge", lambda: px.s.executor_in_charge == 1, 2); check("stops after the pilot selected the mode again", px.until("at rest", lambda: px.speed < 0.1, 6)); q = px.pos; time.sleep(4); log(f"      was at {p}, stopped at {q}, now at {px.pos}"); check("holds where it has stopped", px.speed < 0.3 and max(abs(a - b) for a, b in zip(q, px.pos)) < 0.5)  # Hold of PX4 goes on to the height of Return, so the vehicle can still climb
    r = report("go_to", v.go_to(10, 0, 7)); check("goals again", r.success)
a = v.land(); time.sleep(2.5); t = time.time(); pilot("mode ext1"); r = report("land, the pilot selects the mode again", a, t); check("ended", ended(r, "The pilot switched the mode")); time.sleep(4); check("holds", px.speed < 0.3 and px.armed, str(px.pos))
check("land", report("land", v.land()).success); px.until("disarmed", lambda: not px.armed, 15)
finish()
