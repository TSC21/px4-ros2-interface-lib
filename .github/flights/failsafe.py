# short
"""GPS is lost during go_to and comes back"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node)
pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(12)).success); time.sleep(1); px4("param set SYS_FAILURE_EN 1")
a = v.go_to(150, 0, 12); time.sleep(2); t = time.time(); px4("failure gps off"); r = report("go_to", a, t); check("failsafe", ended(r, "A failsafe took over"))
r = report("go_to during the failsafe", v.go_to(0, 0, 12)); check("refused", ended(r, NOT_ACTIVE))
t = time.time(); px4("failure gps ok"); check("in charge again", px.until("in charge", lambda: px.s.executor_in_charge == 1 and not px.s.failsafe, 20)); time.sleep(5)
p = px.pos; time.sleep(6); log(f"      {p} -> {px.pos}, {px.mode}"); check("holds, does not go on to the old position", px.speed < 0.3 and px.pos[0] < 100 and px.mode == "EXTERNAL1")
r = report("go_to after the failsafe", v.go_to(10, 0, 8)); check("goals again", r.success, str(px.pos))
check("land", report("land", v.land()).success); px.until("disarmed", lambda: not px.armed, 15)
finish()
