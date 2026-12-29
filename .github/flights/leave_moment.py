# short
"""The pilot selects Hold, and a moment later the application sends a goal. PX4 refuses the command, and the server only hears afterwards who has taken over (it gets the status 0.15 s late). The application has to be told that it was the pilot, and not that PX4 refused"""
from common import *
import collections
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px = Px4(); server = Server(arguments=late_status(px, 0.15)); v = Vehicle(node); pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(10)).success); heard = collections.Counter(); late = 0
def refused(): return open(f"{LOG}/px4.log", errors="replace").read().count("not in charge (in charge")
before = refused()
def quiet(c): subprocess.run(["px4-commander"] + c.split(), stdout=subprocess.DEVNULL)
for i in range(10):
    for name, call in (("go_to", lambda: v.go_to(10, 0, 10)), ("land", v.land), ("rtl", v.rtl), ("takeoff", lambda: v.takeoff(2))):
        time.sleep(0.03 * (i % 5)); quiet("mode auto:loiter"); time.sleep(0.03 + 0.01 * (i % 5)); a = call(); time.sleep(0.8); r = a.wait() if a.done() else None; time.sleep(0.4)
        # If both commands arrive in the same cycle, PX4 can take the one of the executor. Then the goal may go on, that is not what this flight is about
        if px.mode != "AUTO_LOITER" or px.s.executor_in_charge: late += 1; log(f"      not counted, PX4 took the command of the executor: {px.mode}, in charge {px.s.executor_in_charge}, {tuple(r) if r else 'runs'}")
        else: heard[(name, r.message if r else "STILL RUNS")] += 1
        quiet("mode auto:loiter"); time.sleep(0.5); quiet("mode ext1"); time.sleep(1.0)
for k, n in sorted(heard.items()): log(f"  {n:2d} x {k}")
n = sum(heard.values()); wrong = {k: x for k, x in heard.items() if k[1] != "The pilot switched the mode"}; check("the reason is the pilot", not wrong, str(wrong)); check("at least 20 of 40 count", n >= 20, f"{n}, and {late} times PX4 took the other command"); check("PX4 has refused at least 10 commands", refused() - before >= 10, f"{refused() - before}")
pilot("mode auto:land"); px.until("disarmed", lambda: not px.armed, 90, quiet=True); check("server alive", server.alive()); finish()
