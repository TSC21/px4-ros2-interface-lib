"""rtl and cancel in the first seconds of a takeoff (see PX4 issue 30476)"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1)
for name in ("rtl", "cancel", "go_to", "land"):
    for delay in (0.3, 0.8, 1.3, 1.6, 2.0, 2.5, 3.0, 4.0):
        a = v.takeoff(5); px.until("armed", lambda: px.armed, 5); time.sleep(delay); landed = px.landed
        b = {"rtl": v.rtl, "cancel": lambda: a, "go_to": lambda: v.go_to(5, 0, 4), "land": v.land}[name]()
        if name == "cancel": a.cancel()
        t = time.time(); px.until("", lambda: b.done(), 60, quiet=True); r = b.wait() if b.done() else None; took = time.time() - t
        if name == "go_to" and not r.success: log(f"      the takeoff: {tuple(a.wait())}")
        log(f"  -> {name} {delay} s after arming, landed={landed}: {tuple(r) if r else 'STILL RUNS'} after {time.time() - t:.1f} s")
        t = time.time()
        while px.armed and time.time() - t < 14: time.sleep(0.1)
        log(f"      then: armed={px.armed} landed={px.landed} {px.mode} {px.pos}"); stuck = r is None or (px.armed and px.pos[2] < 0.5)
        good = check(f"not stuck just above the ground ({name} {delay})", not stuck)
        if landed: good = check(f"on the ground it ends at once ({name} {delay})", took < 3, f"{took:.1f} s") and good
        if px.armed: v.land().wait(); px.until("disarmed", lambda: not px.armed, 30, quiet=True) or pilot("disarm -f")
        time.sleep(2)
        if not good: select_again()  # So that the next case starts from the same state
finish()
