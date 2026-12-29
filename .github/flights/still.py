"""The server refuses old goals after it stood still. Does it also do that when it only waited for PX4, and what about a land() that somebody needs now?"""
# params: COM_MODE_ARM_CHK=0
from common import *
import collections
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1); agent = int(open("/tmp/agent.pid").read()); check("takeoff", report("takeoff", v.takeoff(12)).success); heard = collections.Counter()
log("--- the agent stands still for about 1 s while a go_to is sent, then land() comes at once")
for i, gap in enumerate((0.95, 1.0, 1.05, 1.1, 1.0, 1.05)):
    if px.s.executor_in_charge != 1: pilot("mode posctl"); time.sleep(0.6); pilot("mode ext1"); time.sleep(2)
    if not px.armed: v.takeoff(12).wait()
    box = []; os.kill(agent, signal.SIGSTOP); th = threading.Thread(target=lambda: box.append(v.go_to(20 * (i % 2), 0, 12))); th.start(); time.sleep(gap); os.kill(agent, signal.SIGCONT); th.join(); a = box[0]; b = v.land(); time.sleep(0.8); rb = tuple(b.wait()) if b.done() else "runs"
    log(f"  agent {gap} s: go_to {tuple(a.wait()) if a.done() else 'runs'}, land {rb}, {px.mode}, in charge {px.s.executor_in_charge}, failsafe {px.s.failsafe}"); heard[str(rb)] += 1
    b.cancel(); time.sleep(1.5); v.go_to(0, 0, 12).wait()
log("land() heard:", dict(heard)); check("land is never refused because of the server's own waiting", not any(k.startswith("(9") for k in heard), str(dict(heard)))
log("--- the same with a go_to in place of land()"); refused = 0; waited = 0
for i, gap in enumerate((0.95, 1.0, 1.05, 1.0, 1.05, 1.0)):
    if px.s.executor_in_charge != 1: pilot("mode posctl"); time.sleep(0.6); pilot("mode ext1"); time.sleep(2)
    if not px.armed: v.takeoff(12).wait()
    box = []; os.kill(agent, signal.SIGSTOP); th = threading.Thread(target=lambda: box.append(v.go_to(20 * (i % 2), 0, 12))); th.start(); time.sleep(gap); os.kill(agent, signal.SIGCONT); th.join(); a = box[0]; b = v.go_to(5, 0, 12); time.sleep(0.8); ra = a.wait().message if a.done() else "runs"; rb = b.wait().message if b.done() else "runs"
    waited += ra == "PX4 did not answer"; refused += rb == "The server did not answer in time"; log(f"  agent {gap} s: go_to '{ra}', the next one '{rb}', {px.mode}, in charge {px.s.executor_in_charge}"); time.sleep(1.5)
check("the server waited for PX4 at least once", waited > 0, f"{waited} of 6"); check("a goal is not refused because the server waited for PX4", refused == 0, f"{refused} of 6")
log("--- the server stands still for 3 s (SIGSTOP) during a hold, then land()"); server.kill(signal.SIGSTOP); time.sleep(3); server.kill(signal.SIGCONT); time.sleep(0.05); b = v.land(); time.sleep(0.8); log("      land:", tuple(b.wait()) if b.done() else "runs", px.mode, px.s.failsafe); time.sleep(2); b = v.land(); time.sleep(0.8); log("      land 2 s later:", tuple(b.wait()) if b.done() else "runs", px.mode)
if px.armed: pilot("mode auto:land"); px.until("disarmed", lambda: not px.armed, 60, quiet=True)
given_up = open(f"{LOG}/px4.log", errors="replace").read().count("flagging unresponsive"); alive = server.alive()  # PX4 takes a mode back three times. After the fourth time the library ends the program
check("the server lives, or PX4 has given the mode up more than three times", alive or (given_up > 3 and server.p.poll() == 1), f"alive: {alive}, exit code {server.p.poll()}, given up {given_up} times"); finish()
