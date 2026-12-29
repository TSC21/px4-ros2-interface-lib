# short
"""land and rtl are canceled in the last meters and after the touchdown: nothing hops, and no armed vehicle stays on the ground"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1)
for name in ("land", "rtl"):
    for what, f in (("2 m above the ground", lambda: px.pos[2] < 2), ("0.5 m above it", lambda: px.pos[2] < 0.5), ("0.3 s after the touchdown", lambda: px.landed), ("1.5 s after it", lambda: px.landed)):
        check("takeoff", v.takeoff(4).wait().success); g = getattr(v, name)(); time.sleep(1); px.until(what, f, 60, quiet=True); time.sleep({"0": 0.3, "1": 1.5}.get(what[0], 0) if "s after" in what else 0)
        z = px.pos[2]; landed = px.landed; g.cancel(); r = g.wait(); t = time.time(); top = -9.0
        while time.time() - t < 8 and px.armed: top = max(top, -px.p.z); time.sleep(0.05)
        log(f"  {name} canceled {what} (at {z} m, landed={landed}): {tuple(r)}; after {time.time() - t:.1f} s armed={px.armed} {px.mode} at {px.pos}, highest {top:.2f} m")
        check("holds in the air, or is off on the ground", (px.armed and px.pos[2] > 0.25) if not landed else not px.armed, f"{px.pos}"); check("no hop", landed is False or top < z + 0.3, f"{top:.2f} m")
        if px.armed: check("land", v.land().wait().success)
        time.sleep(1)
finish()
