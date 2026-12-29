# params: SYS_FAILURE_EN=1 RTL_RETURN_ALT=45
"""GNSS is lost in flight and comes back in flight. After land and rtl PX4 goes on with the landing or return, because that was selected last. After go_to the vehicle holds its position. In all cases the call has ended, and the application may call again without the pilot"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1)
for name, call, goes_on in (("go_to", lambda: v.go_to(150, 0, 45), "EXTERNAL1"), ("land", v.land, "AUTO_LAND"), ("rtl", v.rtl, "AUTO_RTL")):
    if not px.armed or px.landed: check("takeoff", report("takeoff", v.takeoff(45)).success)
    check("go_to", report("go_to", v.go_to(60, 0, 45)).success); a = call(); px4("failure gps off"); check(f"{name}: a failsafe takes over", px.until("failsafe", lambda: px.s.failsafe, 30, quiet=True)); r = report(name, a); check(f"{name}: the call has ended", ended(r, "A failsafe took over"), r.message)
    log(f"      PX4 is in {px.mode} at {px.pos}"); px4("failure gps ok"); check("it clears in flight", px.until("in charge again", lambda: px.s.executor_in_charge == 1 and not px.s.failsafe, 40, quiet=True) and not px.landed, str(px.pos)); time.sleep(3)
    check(f"{name}: PX4 goes on with {goes_on}", px.mode == goes_on, f"{px.mode} at {px.pos}"); p = px.pos; time.sleep(6)
    if name == "go_to": check("it holds its position", px.speed < 0.3 and max(abs(x - y) for x, y in zip(p, px.pos)) < 1, f"{p} to {px.pos}")
    else: log(f"      {p} to {px.pos} in 6 s")
    check("the application may call again without the pilot", report("go_to", v.go_to(40, 0, 30)).success)
check("land", report("land", v.land()).success); finish()
