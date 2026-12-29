"""Used by clock, clock_udp and clock_real. The clock of the onboard computer jumps during go_to: 5 s back, an hour forward, an hour back. The setpoints have to go on, and calls have to be answered"""
import struct
from common import *
from px4_msgs.msg import GotoSetpoint
from px4_ros2_sdk import Vehicle

m0 = time.monotonic(); total = 0.0; times = []; modes = []
def say(*a): print(f"{time.monotonic() - m0:7.2f}", *a, flush=True)
def shift(s):
    """Only for the agent, the server and the application, with clockstep.c"""
    global total; total += s; f = open("/tmp/clock_offset", "r+b"); f.write(struct.pack("<q", int(total * 1e9))); f.close()
def set_clock(s):
    """The clock of the computer itself, PX4 sees it too. The container needs the capability SYS_TIME"""
    r = subprocess.run(["date", "-s", f"@{time.time() + s:.3f}"], capture_output=True, text=True); check("the clock of the computer can be set", r.returncode == 0, r.stderr.strip())
def status(m):
    k = (NAV.get(m.nav_state, str(m.nav_state)), m.executor_in_charge, m.failsafe)
    if not modes or modes[-1][1] != k: modes.append((time.monotonic(), k)); say("      PX4:", k, "at", px.pos)

def run(jump):
    global px
    rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); listen(px, GotoSetpoint, "fmu/in/goto_setpoint", lambda m: times.append(time.monotonic())); listen(px, VehicleStatus, "fmu/out/vehicle_status", status); pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(10)).success); north = 80
    for step in (0, -5, 3600, -3600):
        a = v.go_to(north, 0, 10); north = 80 - north; time.sleep(4)
        if step: jump(step); say(f"--- the clock jumps by {step} s, now {time.strftime('%H:%M:%S')}")
        else: say("--- no jump, for comparison")
        t = time.monotonic(); n = len(modes); time.sleep(14); mine = [x for x in times if t - 1 < x < t + 14]; gap = max((b - c for c, b in zip(mine, mine[1:] + [t + 14])), default=99)
        say(f"      jump {step} s: longest pause of the setpoints in the 14 s after it {gap:.2f} s, now {px.mode} at {px.pos} with {px.speed:.1f} m/s, the call: {tuple(a.wait()) if a.done() else 'runs'}, server alive {server.alive()}")
        check(f"jump {step}: the setpoints go on", gap < 0.5, f"{gap:.2f} s"); check(f"jump {step}: PX4 keeps the mode", not modes[n:], str([x[1] for x in modes[n:]]))
        b = v.go_to(40, 0, 10); t = time.monotonic()
        while not b.done() and time.monotonic() - t < 40: time.sleep(0.05)
        check(f"jump {step}: the next go_to works", b.done() and b.wait().success, str(tuple(b.wait())) if b.done() else "it still runs after 40 s")
    a = v.land(); t = time.monotonic()
    while not a.done() and time.monotonic() - t < 60: time.sleep(0.05)
    check("land", a.done() and a.wait().success); check("server alive", server.alive()); finish()
