# short
"""The server sees the vehicle armed, then the vehicle is disarmed, then the takeoff command arrives, and the pilot arms by hand later. PX4 accepts that takeoff command while it is disarmed, and waits in Takeoff. It only passes if this order was met"""
from common import *
from px4_msgs.msg import VehicleCommand
from px4_ros2_sdk import Vehicle

class Monitor(Px4):
    """Holds the takeoff command back. It stops the server as soon as that has sent the arm command. When PX4 reports the arming, it stops the DDS agent and lets the server go on, so the takeoff command waits at the agent"""
    step = arms = 0
    def __init__(self):
        super().__init__(); listen(self, VehicleCommand, "fmu/in/vehicle_command_mode_executor", self._command)
    def _command(self, m):
        self.arms += m.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM and m.param1 == 1
        if self.step == 1 and m.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM and m.param1 == 1: os.kill(server.p.pid, signal.SIGSTOP); self.step = 2
    def _status(self, m):
        super()._status(m)
        if self.step == 2 and self.armed: os.kill(agent, signal.SIGSTOP); os.kill(server.p.pid, signal.SIGCONT); self.step = 3

ORDER = [("armed", "EXTERNAL1"), ("disarmed", "EXTERNAL1"), ("disarmed", "AUTO_TAKEOFF")]
agent = int(open("/tmp/agent.pid").read()); rclpy.init(); node = rclpy.create_node("app"); px, server = Monitor(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1); hits = tries = 0
while hits < 3 and tries < 10:
    n = len(px.history); px.arms = 0; px.step = 1; tries += 1; a = v.takeoff(5); px.until("the takeoff command is held back", lambda: px.step == 3, 3, quiet=True); held = px.step == 3; px.step = 0; pilot("disarm -f"); time.sleep(0.2)
    os.kill(server.p.pid, signal.SIGCONT); os.kill(agent, signal.SIGCONT); r = a.wait(); time.sleep(2); order = []; since = []
    for x in px.history[n:]:
        k = ("armed" if x[1] else "disarmed", x[2])
        if not order or order[-1] != k: order.append(k); since.append(x[0])
    at = next((j for j in range(len(order)) if order[j:j + 3] == ORDER), None); hits += at is not None
    log(f"  try {tries}: {tuple(r)}, held back: {held}, order {'met' if at is not None else 'not met'}: {' > '.join(' '.join(k) for k in order)}" + (f", in Takeoff for {since[at + 3] - since[at + 2]:.2f} s" if at is not None and len(since) > at + 3 else ""))
    if at is None:  # The library repeats its arm command after 0.3 s without an answer. If it arrives after the disarm, it arms the vehicle again
        check("another order only because the library has repeated its arm command", px.arms > 1, f"{px.arms} arm commands")
        if px.armed: pilot("mode auto:land"); px.until("disarmed", lambda: not px.armed, 60, quiet=True)
        pilot("mode auto:loiter"); time.sleep(1); pilot("mode ext1"); time.sleep(1); continue
    check("the application is told", ended(r, "The vehicle was disarmed")); time.sleep(3); pilot("arm"); time.sleep(4); up = not px.landed or px.mode != "EXTERNAL1"; check("nothing flies when the pilot arms by hand", not up, f"{px.mode} {px.pos}")
    if up: pilot("mode auto:land"); px.until("disarmed", lambda: not px.armed, 60, quiet=True); pilot("mode auto:loiter"); time.sleep(1); pilot("mode ext1")
    else: pilot("disarm -f"); time.sleep(0.5); select_again()
    time.sleep(1)
check("the order was met 3 times", hits == 3, f"{hits} of {tries}"); check("a normal takeoff after it", report("takeoff", v.takeoff(3)).success); check("land", v.land().wait().success)
finish()
