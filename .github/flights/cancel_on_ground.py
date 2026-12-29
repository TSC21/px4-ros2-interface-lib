"""A takeoff that ends on the ground does not leave the motors running: canceled or replaced at once and a bit later"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1)
for wait in (0, 0.05, 0.1, 0.2, 0.3, 0.5, 1.0):
    for name in ("cancel", "land", "rtl"):
        n = len(px.history); t = time.time(); a = v.takeoff(5); time.sleep(wait); b = None
        if name == "cancel": a.cancel()
        else: b = getattr(v, name)()
        r = a.wait(); check(f"{name} after {wait} s", ended(r, "Canceled" if name == "cancel" else "Replaced by a new goal"), r.message); s = b.wait() if b else None; t1 = time.time()
        time.sleep(0.4); off = px.until("disarmed", lambda: not px.armed, 13, quiet=True); up = [h[0] for h in px.history[n:] if h[1]]; down = [h[0] for h in px.history[n:] if not h[1]]
        log(f"  {name} after {wait} s: {tuple(r)} {tuple(s) if s else ''}, armed for {down[-1] - up[0]:.1f} s" if up and down else f"  {name} after {wait} s: {tuple(r)} {tuple(s) if s else ''}, never seen armed")
        check("motors off within 2 s", off and (not up or down[-1] - t1 < 2), f"{down[-1] - t1:.1f} s after the end" if up and down else ""); time.sleep(1.5)
r = report("takeoff after all this", v.takeoff(3)); check("takeoff still works", r.success); r = within(3, v.go_to(200e3, 0, 5)); check("200 km is refused", r and ended(r, "The position is more than 100 km from home"), str(r)); check("land", report("land", v.land()).success)
finish()
