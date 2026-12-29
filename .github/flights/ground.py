# short
"""go_to to the ground and below it, right after a takeoff and later; land in the same situations"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1)

def watch(name, seconds=25):
    """Counts how often the vehicle lands and lifts off again"""
    t = time.time(); n = 0; was = px.landed; top = -99.0
    while time.time() - t < seconds and px.armed:
        if px.landed != was: was = px.landed; n += was; log(f"      landed={was} at {px.pos}")
        top = max(top, -px.p.z); time.sleep(0.05)
    log(f"      {name}: touched down {n} times, armed={px.armed} after {time.time() - t:.1f} s, {px.mode}, highest {top:.2f} m"); return n, px.armed

check("takeoff", report("takeoff", v.takeoff(3)).success); rs = [within(3, v.go_to(3, 0, up)) for up in (0, -1, -5)]; check("a height of 0 and below is refused", all(r and ended(r, "The height has to be positive") for r in rs), str(rs)); time.sleep(2); check("holds", px.speed < 0.3 and px.pos[2] > 2.4, str(px.pos)); report("land", v.land())
for name, wait, up in (("go_to 0.1 m right after the takeoff", 0, 0.1), ("go_to 0.1 m, 5 s after it", 5, 0.1), ("land right after the takeoff", 0, None), ("land 5 s after it", 5, None)):
    check("takeoff", report("takeoff", v.takeoff(3)).success); time.sleep(wait)
    a = v.land() if up is None else v.go_to(3, 0, up); n, armed = watch(name); log(f"      ended: {a.done()} {a.wait() if a.done() else ''}")
    if up is None: check(name, n <= 1 and not armed)
    if px.armed: v.land(); px.until("disarmed after land", lambda: not px.armed, 20, quiet=True) or pilot("disarm -f")
    time.sleep(3)
finish()
