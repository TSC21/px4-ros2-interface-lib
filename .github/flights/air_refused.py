# short
"""In the air PX4 does not answer a takeoff command, because the DDS agent stands still. No disarm may go to the flying vehicle. It only passes if that has happened"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1); agent = int(open("/tmp/agent.pid").read()); check("takeoff", report("takeoff", v.takeoff(6)).success); time.sleep(1); hits = tries = 0
def denied(): return open(f"{LOG}/px4.log", errors="replace").read().lower().count("disarming denied")
while hits < 3 and tries < 16:  # The command leaves 0.2 to 0.4 s after the answer and is repeated for 0.9 s. After about 1.2 s without the agent PX4 gives the mode up
    if px.s.executor_in_charge != 1 or px.s.failsafe: pilot("mode auto:loiter"); time.sleep(1.5); pilot("mode ext1"); time.sleep(2)
    n = denied(); gap = 1.05 + 0.05 * (tries % 4); tries += 1; a = v.takeoff(1); time.sleep(0.18); os.kill(agent, signal.SIGSTOP); time.sleep(gap); os.kill(agent, signal.SIGCONT); r = a.wait(); hit = "PX4" in r.message; hits += hit; time.sleep(3)
    log(f"  the agent stood still for {gap:.2f} s: {tuple(r)}, 'disarming denied' in PX4's log: {denied() - n}, {px.pos} {px.mode}, in charge {px.s.executor_in_charge}"); check("no disarm to a flying vehicle", denied() == n and px.armed)
    if not server.alive(): log("server ended", server.log()[-200:]); break
check("PX4 did not answer or refused at least 3 times", hits >= 3, f"{hits} of {tries}")
if px.armed: pilot("mode auto:land"); px.until("disarmed", lambda: not px.armed, 90, quiet=True)
finish()
