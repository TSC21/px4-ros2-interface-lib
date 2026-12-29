# short
"""First flight: the four calls, progress, two positions, landing, a second takeoff and return"""
from common import *
from px4_ros2_sdk import Vehicle  # noqa

rclpy.init()
node = rclpy.create_node("app")
px, server = Px4(), Server()
v = Vehicle(node)
r = report("takeoff before the mode is selected", v.takeoff(5)); check("refused", not r.success)
pilot("mode ext1"); time.sleep(1)
z0 = px.p.z
r = report("go_to while disarmed", v.go_to(1, 0, 5)); check("on the ground", r.message == "The vehicle has not taken off", r.message)
t = time.time(); task = v.takeoff(5)
while not task.done(): log(f"    left {task.distance_remaining():.2f} m at {px.pos} {px.mode}"); time.sleep(1)
r = report("takeoff 5", task, t); h = z0 - px.p.z; check("takeoff", r.success); check("the height is reached when the call ends, and the mode of the SDK holds it", abs(h - 5) < 0.6 and px.mode == "EXTERNAL1", f"{h:.2f} m above the start, {px.mode}"); time.sleep(4)
check("height", abs(z0 - px.p.z - 5) < 0.5, f"{z0 - px.p.z:.2f} m above the start")
for n, e, u in ((8, 0, 6), (0, 5, 5)):
    t = time.time(); r = report(f"go_to {n} {e} {u}", v.go_to(n, e, u), t); check("go_to", r.success, str(px.pos))
r = report("go_to with heading", v.go_to(0, 0, 5, heading=1.57)); check("heading", r.success and abs(px.p.heading - 1.57) < 0.13, f"{px.p.heading:.2f} rad")
r = report("go_to without a heading", v.go_to(3, 0, 5)); check("a go_to without a heading keeps it", r.success and abs(px.p.heading - 1.57) < 0.13, f"{px.p.heading:.2f} rad")
t = time.time(); r = report("land", v.land(), t); check("land", r.success)
px.until("disarmed", lambda: not px.armed, 15)
time.sleep(2)
r = report("takeoff 3", v.takeoff(3)); check("second takeoff", r.success)
r = report("go_to", v.go_to(10, 0, 3)); check("go_to", r.success)
task = v.rtl(); t = time.time()
while not task.done(): log(f"    left {task.distance_remaining():.2f} m at {px.pos} {px.mode}"); time.sleep(4)
r = report("rtl", task, t); check("rtl", r.success)
px.until("disarmed", lambda: not px.armed, 15)
check("no disarm was sent in flight", "disarming denied" not in open(f"{LOG}/px4.log", errors="replace").read().lower()); check("server alive", server.alive()); server.kill(signal.SIGINT); time.sleep(3); log("server exit code", server.p.poll())
finish()
