# params: RTL_RETURN_ALT=15
"""The server is killed during go_to, while it holds, during land, rtl and takeoff"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node)
def next_server(takeoff=True):
    px.until("disarmed", lambda: not px.armed, 150); time.sleep(3); px4("param set COM_MODE0_HASH 0"); server.start(); time.sleep(1); pilot("mode ext1"); time.sleep(1)
    if takeoff: check("takeoff", report("takeoff", v.takeoff(5)).success); time.sleep(1)
pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(5)).success)
a = v.go_to(80, 0, 6); time.sleep(3); t = time.time(); server.kill(); check("PX4 returns", px.until("Return", lambda: px.mode == "AUTO_RTL", 10)); log(f"      failsafe={px.s.failsafe}")
r = report("go_to", a, t); check("the call ends", ended(r, "The connection to the server is lost"))
r = report("land without a server", v.land()); check("no server", r.reason == 9, r.message)  # DDS lists the dead server for 20 s, so both sentences are right
next_server(); check("go_to", report("go_to", v.go_to(5, 0, 5)).success); server.kill(); check("PX4 returns, killed while it holds", px.until("Return", lambda: px.mode == "AUTO_RTL", 10))
next_server(); a = v.land(); time.sleep(1.5); server.kill(); t = time.time(); check("the landing continues", px.until("disarmed", lambda: not px.armed, 40)); log("      modes:", [h[2] for h in px.history if h[0] > t - 1])
check("no other mode", {h[2] for h in px.history if h[0] > t - 1 and h[1]} <= {"AUTO_LAND"})
next_server(); check("go_to", report("go_to", v.go_to(15, 0, 5)).success); a = v.rtl(); time.sleep(2); server.kill(); t = time.time(); check("the return continues", px.until("disarmed", lambda: not px.armed, 150), str(px.pos)); check("no other mode", {h[2] for h in px.history if h[0] > t - 1 and h[1]} <= {"AUTO_RTL"}, str([h[2] for h in px.history if h[0] > t - 1])); check("it is home", max(map(abs, px.pos[:2])) < 2, str(px.pos))
next_server(takeoff=False); a = v.takeoff(10); px.until("climbing", lambda: px.pos[2] > 2, 30); server.kill(); t = time.time(); check("the takeoff continues", px.until("near its height", lambda: px.pos[2] > 8.5, 30), str(px.pos)); time.sleep(8); log("      modes:", [h[2] for h in px.history if h[0] > t - 1]); check("it holds there", px.speed < 0.3 and px.pos[2] > 8.5, f"{px.pos} {px.mode}"); pilot("mode auto:land"); px.until("disarmed", lambda: not px.armed, 60)
finish()
