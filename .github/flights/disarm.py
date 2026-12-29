# short
"""The pilot disarms by force during land and during go_to, then arms again in this mode"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node)
pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(2)).success); time.sleep(2)
a = v.land(); px.until("low", lambda: px.p.z > -0.8, 20); t = time.time(); pilot("disarm -f"); r = report("land", a, t); check("land ends", ended(r, "The vehicle was disarmed")); r = v.takeoff(2).wait(); time.sleep(3); check("a program cannot arm again after the pilot has disarmed", ended(r, PILOT_NEEDED) and not px.armed, r.message)
check("still in charge", px.s.executor_in_charge == 1); pilot("arm"); px.until("armed", lambda: px.armed, 3); p = px.pos; time.sleep(6); check("stays on the ground", px.landed and max(abs(a - b) for a, b in zip(p, px.pos)) < 0.5, f"{p} -> {px.pos}, armed={px.armed}")
pilot("disarm"); time.sleep(1); check("nor after the pilot has armed and disarmed by hand", ended(v.takeoff(2).wait(), PILOT_NEEDED) and not px.armed); select_again(); check("takeoff after the pilot has selected the mode again", report("takeoff", v.takeoff(1.5)).success)
a = v.go_to(20, 0, 1); time.sleep(2); t = time.time(); pilot("disarm -f"); r = report("go_to", a, t); check("go_to ends", ended(r, "The vehicle was disarmed")); time.sleep(3)
pilot("arm"); px.until("armed", lambda: px.armed, 3); p = px.pos; time.sleep(6); check("does not fly to the old position", px.landed and max(abs(a - b) for a, b in zip(p, px.pos)) < 0.5, f"{p} -> {px.pos}, armed={px.armed}")
pilot("disarm"); time.sleep(1); select_again(); check("takeoff", report("takeoff", v.takeoff(2)).success); check("go_to", report("go_to", v.go_to(4, 0, 2)).success); time.sleep(1); pilot("disarm -f"); log("      disarmed while it holds, no goal is running"); time.sleep(1); r = v.takeoff(2).wait(); time.sleep(3); check("a program cannot arm again after a disarm without a goal", ended(r, PILOT_NEEDED) and not px.armed, r.message)
pilot("arm"); px.until("armed", lambda: px.armed, 3); p = px.pos; time.sleep(6); check("stays on the ground, no goal was running", px.landed and max(abs(a - b) for a, b in zip(p, px.pos)) < 0.5, f"{p} -> {px.pos}, armed={px.armed}")
pilot("disarm"); time.sleep(1); check("server alive", server.alive())
finish()
