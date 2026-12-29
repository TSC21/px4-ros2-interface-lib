"""A takeoff is canceled on the ground and the next call comes at once, as a careful program does it: cancel, then land"""
# params: COM_MODE_ARM_CHK=0
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1); crashes = 0
for name, call in (("land", v.land), ("rtl", v.rtl), ("takeoff", lambda: v.takeoff(3)), ("land twice", lambda: (v.land(), v.land())[1])):
    for i, (delay, wait) in enumerate(((0.0, True), (0.3, True), (0.6, True), (0.6, False), (1.0, True))):
        if not server.alive():
            crashes += 1; log("      THE SERVER HAS ENDED:", server.log().strip().splitlines()[-1][:200], "exit", server.p.poll()); server.start(); time.sleep(1); pilot("mode auto:loiter"); time.sleep(0.5); pilot("disarm -f"); pilot("mode ext1"); time.sleep(1)
        a = v.takeoff(5); time.sleep(delay); a.cancel()
        if wait: a.wait()
        t = time.time(); b = call(); time.sleep(2.5); r = tuple(b.wait()) if b.done() else "runs"; log(f"  cancel after {delay} s, then {name} ({'waited' if wait else 'at once'}): takeoff {tuple(a.wait())}, {name} -> {r}; armed={px.armed} {px.mode} {px.pos}")
        if name != "takeoff": check(f"motors off 2.5 s later ({name} {delay})", not px.armed, px.mode)
        elif not px.armed: check("a disarmed vehicle is not left in Takeoff", px.mode != "AUTO_TAKEOFF", px.mode)
        if name == "takeoff" and b.done() and not px.armed: pilot("arm"); time.sleep(4); check("nothing flies when the pilot arms", px.landed or not px.armed, f"{px.mode} {px.pos}")
        if px.armed: v.land(); px.until("disarmed", lambda: not px.armed, 25, quiet=True) or pilot("disarm -f")
        time.sleep(0.7)
check("the server has survived everything", crashes == 0 and server.alive(), f"{crashes} times not"); finish()
