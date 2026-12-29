"""Goals that are refused: before the mode is selected, not armed, PX4 refuses to arm, values that are not valid"""
import math
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node)
for name, call in (("takeoff", lambda: v.takeoff(5)), ("go_to", lambda: v.go_to(1, 0, 5)), ("land", v.land), ("rtl", v.rtl)):
    r = report(f"{name} before the mode is selected", call()); check(f"{name} refused", ended(r, NOT_ACTIVE))
check("server says why", server.log().count("Rejecting") == 4)
pilot("mode ext1"); time.sleep(1)
r = report("go_to on the ground", v.go_to(1, 0, 5)); check("go_to refused", ended(r, "The vehicle has not taken off"))
for name, call in (("land", v.land), ("rtl", v.rtl)):
    r = report(f"{name} while disarmed", call()); check(f"{name} refused", ended(r, "The vehicle is not armed"))
px4("param set COM_ARM_MIS_REQ 1"); time.sleep(2); t = time.time()
r = report("takeoff, PX4 refuses to arm", v.takeoff(5), t); check("arming refused", ended(r, "PX4 refused to arm")); check("still disarmed", not px.armed)
px4("param set COM_ARM_MIS_REQ 0"); time.sleep(2)
for h in (0, -1, float("nan"), float("inf")):
    r = report(f"takeoff({h})", v.takeoff(h)); check("refused", ended(r, "The height has to be positive"))
check("still disarmed", not px.armed)
for i in range(20):
    tasks = [v.takeoff(1.5 + 0.1 * k) for k in range(2)]; rs = [t.wait() for t in tasks]
    log(f"two takeoffs at once, {i + 1}:", [tuple(r) for r in rs]); check("one of them flies", [r.success for r in rs].count(True) == 1 and server.alive())
    if i % 5 == 4: check("land", v.land().wait().success); px.until("disarmed", lambda: not px.armed, 15); time.sleep(1)
r = report("takeoff 3", v.takeoff(3)); time.sleep(3); z = px.p.z
r = report("takeoff 2 while flying", v.takeoff(2)); time.sleep(3); check("2 m higher", r.success and abs(z - px.p.z - 2) < 0.5, f"{z - px.p.z:.2f} m")
r = within(3, v.go_to(1e30, 0, 5)); check("a go_to to 1e30 m is refused", r and ended(r, "The position is more than 100 km from home"), str(r))
task = v.go_to(20, 0, 5); time.sleep(1)
r = report("go_to with nan while another one runs", v.go_to(float("nan"), 0, 5)); check("refused", ended(r, "The position and the heading have to be finite"))
r = report("  the one that runs", task); check("the running goal goes on", r.success, str(px.pos))
a = v.go_to(20, 0, 5, heading=1e9); px.until("", a.done, 40, quiet=True); check("a go_to with a very large heading ends", a.done() and a.wait().success and server.alive(), f"{tuple(a.wait()) if a.done() else 'still runs'}, heading {px.p.heading:.2f} rad")
r = report("go_to with heading -30", v.go_to(20, 0, 5, heading=-30)); check("it ends", r.success and abs(px.p.heading - math.remainder(-30, 2 * math.pi)) < 0.13, f"heading {px.p.heading:.2f} rad")
r = report("land", v.land()); px.until("disarmed", lambda: not px.armed, 15)
finish()
