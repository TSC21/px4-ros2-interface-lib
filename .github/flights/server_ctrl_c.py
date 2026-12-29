# short
"""Ctrl-C on the server during go_to and while it holds"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node)
pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(5)).success)
a = v.go_to(80, 0, 6); time.sleep(3); t = time.time(); server.kill(signal.SIGINT); check("PX4 returns", px.until("Return", lambda: px.mode == "AUTO_RTL", 10)); log(f"      failsafe={px.s.failsafe}")
r = report("go_to", a, t); check("the call ends after 10 s", ended(r, "The connection to the server is lost") and 9 < time.time() - t < 12, f"{time.time() - t:.1f} s")
time.sleep(1); log("server exit code", server.p.poll()); check("server ends without an error", server.p.poll() == 0)
px.until("disarmed", lambda: not px.armed, 150); time.sleep(3); server.start(); pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(5)).success); time.sleep(1)
a = v.land(); time.sleep(1.5); t = time.time(); server.kill(signal.SIGINT); check("the landing continues", px.until("disarmed", lambda: not px.armed, 40)); check("no other mode", {h[2] for h in px.history if h[0] > t and h[1]} <= {"AUTO_LAND"}, str([h[2] for h in px.history if h[0] > t]))
finish()
