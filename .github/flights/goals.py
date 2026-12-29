# short
"""One goal replaces another, cancel, goals right after each other"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node)
pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(5)).success); time.sleep(2)

def stop_distance(name, call):
    """Cancels a call and measures how far the vehicle still moves and whether it comes back"""
    p0, s0, t = px.p, px.speed, time.time(); call.cancel(); r = report(f"cancel {name}", call, t); check("canceled", ended(r, "Canceled"))
    far = 0.0; d = 0.0
    for _ in range(160):
        time.sleep(0.05); d = ((px.p.x - p0.x) ** 2 + (px.p.y - p0.y) ** 2 + (px.p.z - p0.z) ** 2) ** 0.5; far = max(far, d)
    log(f"      from {s0:.1f} m/s: {far:.1f} m further, stands at {d:.1f} m, {px.speed:.2f} m/s, {px.mode}"); check("holds", px.speed < 0.3 and px.mode == "EXTERNAL1"); check("does not fly back", far - d < 0.6, f"{far - d:.2f} m")

n0 = len(px.history)
for i in range(6): t = time.time(); r = report(f"go_to {i}", v.go_to(8 * (i % 2), 0, 5 + i % 2), t); check("back to back", r.success)
modes = {h[2] for h in px.history[n0:]}; check("no mode switch in between", modes <= {"EXTERNAL1"}, str(modes))
a = v.go_to(60, 0, 6); time.sleep(4); t = time.time(); b = v.go_to(0, 0, 6); r = report("replaced", a, t); check("replaced", ended(r, "Replaced by a new goal")); r = report("  the new one", b); check("new one", r.success, str(px.pos))
a = v.go_to(60, 0, 6); time.sleep(4.5); stop_distance("go_to", a)
a = v.go_to(-20, 0, 6); time.sleep(4); a.cancel(); b = v.go_to(0, 0, 6); r = report("canceled or replaced", a); check("first one ended", not r.success and r.message in ("Canceled", "Replaced by a new goal")); r = report("  the new one", b); check("new one", r.success, str(px.pos))
a = v.land(); time.sleep(3); stop_distance("land", a)
a = v.takeoff(8); time.sleep(3); stop_distance("takeoff", a)
v.go_to(30, 0, 8).wait(); a = v.rtl(); time.sleep(4); stop_distance("rtl", a)
a = v.rtl(); time.sleep(2); t = time.time(); b = v.go_to(20, 5, 8); r = report("rtl replaced", a, t); check("replaced", r.message == "Replaced by a new goal"); check("go_to", report("go_to", b).success, str(px.pos))
a = v.go_to(0, 0, 5); time.sleep(1); b = v.land(); check("replaced", report("go_to", a).message == "Replaced by a new goal"); time.sleep(0.1); c = v.go_to(0, 5, 5); check("replaced", report("land", b).message == "Replaced by a new goal"); r = report("go_to 0.1 s after land", c); check("not lost", r.success, str(px.pos))
a = v.land(); check("land", report("land", a).success); a.cancel(); px.until("disarmed", lambda: not px.armed, 15); check("server alive", server.alive())
finish()
