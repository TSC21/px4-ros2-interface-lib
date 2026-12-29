# short
"""Two real servers for one vehicle: the second one is started while nothing flies and in the middle of goals, and two are started at once"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node)
pause = answers(px)
def ends(name, s, n, t):
    while s.alive() and time.time() - t < 15: time.sleep(0.05)
    said = [w for w in ("Another server is already running", "Registration failed") if w in server.log()[n:]]; took = time.time() - t; time.sleep(1.5); p = pause()  # PX4 does not register anything while the vehicle is armed
    check(f"{name}: the second server says why and ends in an orderly way", bool(said) and s.p.poll() == 1, f"{said} after {took:.2f} s, exit code {s.p.poll()}"); check("the first server answers PX4 all the time", p < 0.9, f"longest pause {p:.2f} s")
    if s.alive(): s.kill()

for i in range(4): n = len(server.log()); t = time.time(); ends("idle", Server(wait=False), n, t)
check("the first server still runs", server.alive()); s = Server(wait=False); time.sleep(8); pilot("mode ext1"); time.sleep(1); r = report("takeoff", v.takeoff(5)); up = px.until("in the air", lambda: px.pos[2] > 4, 30, quiet=True); check("the call tells the truth after somebody has started a second server", r.success and up, f"{tuple(r)}, in the air: {up}")
if s.alive(): s.kill(); s.p.wait()
for i in range(8):
    a = v.go_to(40 * ((i + 1) % 2), 0, 5); time.sleep(1.5); n = len(server.log()); t = time.time(); s = Server(wait=False); ends("during a goal", s, n, t); r = report("the goal that ran", a); check("the goal goes on", r.success, str(px.pos))
for i in range(3):
    n = len(server.log()); t = time.time(); s = Server(wait=False); tasks = []
    while time.time() - t < 7: tasks.append(v.go_to(5 * (len(tasks) % 2), 5 * i, 5)); time.sleep(0.25)
    rs = [x.wait() for x in tasks]; c = {k: [r.reason for r in rs].count(k) for k in sorted({r.reason for r in rs})}; log(f"      {len(tasks)} goals while a second server starts and ends, reasons {c}"); check("the application never hears that the mode is not active", set(c) <= {1, 3} and rs[-1].success)
    ends("many goals", s, n, t)
print(sh("px4-commander status | grep -i external")); check("only one mode is registered", sh("px4-commander status").count("ROS 2 SDK") == 1); check("land", report("land", v.land()).success); px.until("disarmed", lambda: not px.armed, 15)
server.kill(signal.SIGINT); server.p.wait(); time.sleep(2); a, b = Server(wait=False), Server(wait=False); time.sleep(16); alive = [a.alive(), b.alive()]; log("      two started at once, after 16 s:", alive); check("never two", alive.count(True) <= 1)
r = report("a call then", v.takeoff(3)); check("one clear answer", r.reason in (8, 9), r.message)
for s in (a, b):
    if s.alive(): s.kill()
finish()
