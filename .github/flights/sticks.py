# params: COM_RC_IN_MODE=1
"""The pilot takes over with a stick, as in the modes of PX4: a quick movement during go_to, rtl, land and takeoff ends the call and leaves the vehicle in Position mode. A slow movement of the same size does not"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); px.stick = 0.0; time.sleep(1); pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(8)).success)
def move(axis, end, seconds):
    start = getattr(px, axis); t = time.time()
    while time.time() - t < seconds: setattr(px, axis, start + (end - start) * (time.time() - t) / seconds); time.sleep(0.01)
    setattr(px, axis, end)
for name, axis, call in (("go_to", "roll", lambda: v.go_to(80, 0, 8)), ("go_to", "pitch", lambda: v.go_to(-80, 0, 8)), ("rtl", "roll", v.rtl), ("rtl", "yaw", v.rtl), ("land", "roll", v.land), ("land", "stick", v.land), ("takeoff", "roll", lambda: v.takeoff(15))):
    a = call(); time.sleep(2); n = len(px.history); move(axis, 0.5, 2.5); move(axis, 0.0, 2.5) if name == "go_to" else setattr(px, axis, 0.5); slow = any(h[2] == "POSCTL" for h in px.history[n:]); done = a.done(); check(f"{name}, {axis}: a slow movement to half its range does not take over", not slow and not done, f"{px.mode}, the call {'has ended' if done else 'runs'}")
    if name != "go_to": move(axis, 0.0, 2.5)
    if a.done(): a = call(); time.sleep(2)
    t = time.time(); move(axis, 0.5, 0.2); px.until("Position", lambda: px.mode == "POSCTL", 3, quiet=True); took = time.time() - t; r = report(f"{name}, a quick movement of {axis}", a, t); check(f"{name}, {axis}: a quick movement to half its range takes over", ended(r, "The pilot switched the mode") and px.mode == "POSCTL" and px.s.executor_in_charge == 0, f"{px.mode} after {took:.2f} s")
    setattr(px, axis, 0.0); check("it stops when the stick is released", px.until("at rest", lambda: px.speed < 0.3, 8), str(px.pos)); r = v.go_to(0, 0, 8).wait(); check("the application is out", ended(r, NOT_ACTIVE), r.message); pilot("mode ext1"); px.until("in charge", lambda: px.s.executor_in_charge == 1, 3); check("goals again after the pilot has selected the mode", report("go_to", v.go_to(0, 0, 10)).success)
check("land", report("land", v.land()).success); finish()
