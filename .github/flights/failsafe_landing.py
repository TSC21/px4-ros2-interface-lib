# params: SYS_FAILURE_EN=1
"""GNSS is lost and PX4 lands the vehicle by itself, while a program keeps trying to take off. GNSS comes back on the ground. No motor may start until the pilot has selected the mode again, because somebody might walk up to the vehicle. Three times: a go_to was running, the program's own land was running, the program had canceled its land"""
import collections
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1)
def own_land(): a = v.land(); time.sleep(1); return a
def canceled_land(): a = v.land(); time.sleep(1); a.cancel(); a.wait(); return a
def tries(name, seconds, back):
    """The program tries to take off again and again. GNSS comes back at once, or it is back already"""
    n = len(px.history); t = time.time(); heard = collections.Counter(); ready = None; top = px.p.z
    if back: px4("failure gps ok")
    while time.time() - t < seconds:
        r = v.takeoff(3).wait(); heard[tuple(r)] += 1; top = min(top, px.p.z); time.sleep(1)
        if ready is None and px.s.pre_flight_checks_pass and px.p.xy_global: ready = round(time.time() - t, 1)
    log(f"      {seconds} s of trying: {dict(heard)}, PX4 could arm again after {ready} s"); check(f"{name}: no motor starts after a landing by a failsafe", not any(h[1] and not g[1] for g, h in zip(px.history[n - 1:], px.history[n:])))
    check("PX4 could have armed in that time", ready is not None and ready < 30, f"{ready} s"); check("the message says what to do", (4, PILOT_NEEDED) in heard, str(dict(heard)))
def again():
    if px.armed: pilot("mode auto:land"); px.until("disarmed", lambda: not px.armed, 90)
    pilot("mode auto:loiter"); time.sleep(1); pilot("mode ext1"); time.sleep(0.6); r = v.takeoff(3).wait(); check("it flies after the pilot has selected the mode again", r.success, r.message); check("land", r.success and v.land().wait().success); time.sleep(1)
for name, height, before in (("a go_to runs", 12, lambda: v.go_to(60, 0, 12)), ("its own land runs", 25, own_land), ("it has canceled its land", 12, canceled_land)):
    check("takeoff", report("takeoff", v.takeoff(height)).success); a = before(); px4("failure gps off"); check("a failsafe takes over", px.until("failsafe", lambda: px.s.failsafe, 30)); log(f"--- {name}: {tuple(a.wait())}, PX4 is in {px.mode} at {px.pos}")
    px.until("landed and disarmed", lambda: not px.armed, 90); tries(name, 40, True); again()
log("--- GNSS comes back while the vehicle still stands on the ground armed"); px4("param set COM_DISARM_LAND 25"); check("takeoff", report("takeoff", v.takeoff(5)).success); a = v.go_to(60, 0, 5); px4("failure gps off"); px.until("failsafe", lambda: px.s.failsafe, 30); px.until("touchdown", lambda: px.landed, 60); check("it stands there armed", px.armed); n = len(px.history); z = px.p.z; px4("failure gps ok")
back = px.until("PX4 is back in the mode, still armed", lambda: px.armed and px.s.executor_in_charge == 1 and not px.s.failsafe, 20, quiet=True); check("PX4 goes back to the mode while the vehicle is armed", back); heard = collections.Counter(); t = time.time()
while px.armed and time.time() - t < 40: heard[tuple(v.takeoff(3).wait())] += 1; check("it does not take off", px.landed, str(px.pos)) if not px.landed else None; time.sleep(0.5)
log(f"      tried until the disarm: {dict(heard)}"); check("refused while it stands there armed", (4, PILOT_NEEDED) in heard and not any(k[0] == 1 for k in heard), str(dict(heard))); px4("param set COM_DISARM_LAND 2"); tries("GNSS was back before the disarm", 15, False); again()
finish()
