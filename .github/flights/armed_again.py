# short
"""The vehicle is disarmed during land, then the pilot arms it again in this mode. The call has to end, and the mode has to run after the arming"""
from common import *
from px4_msgs.msg import GotoSetpoint
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); setpoints = []; version = getattr(GotoSetpoint, "MESSAGE_VERSION", 0)
px.node.create_subscription(GotoSetpoint, "fmu/in/goto_setpoint" + (f"_v{version}" if version else ""), lambda m: setpoints.append(time.time()), 10)
pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(2)).success); time.sleep(2); check("the mode sends setpoints while it holds", len(setpoints) > 10, str(len(setpoints)))
a = v.land(); px.until("low", lambda: px.p.z > -0.8, 20); pilot("disarm -f"); time.sleep(2); check("the call has ended", a.done(), str(tuple(a.wait())) if a.done() else "it still runs")
time.sleep(3); log(f"      armed={px.armed} {px.mode}, in charge {px.s.executor_in_charge}"); setpoints.clear(); pilot("arm"); px.until("armed", lambda: px.armed, 3); time.sleep(4); check("the mode runs after the vehicle was armed again", len(setpoints) > 10, f"{len(setpoints)} setpoints in {px.mode}"); check("it stays on the ground", px.landed, str(px.pos)); pilot("disarm -f")
finish()
