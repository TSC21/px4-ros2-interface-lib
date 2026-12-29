# short
"""The connection to PX4 is lost during go_to (the DDS agent is killed)"""
from common import *
from px4_ros2_sdk import Vehicle

def commander(): return sh("px4-commander status | grep -E 'rmed|INFO.*  navigation mode|navigation mode|failsafe'").replace("INFO  [commander] ", "").replace("\n", " | ")
rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node)
pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(5)).success)
a = v.go_to(80, 0, 6); time.sleep(3); t = time.time(); os.kill(int(open("/tmp/agent.pid").read()), signal.SIGKILL); log("AGENT: SIGKILL")
seen = False
while time.time() - t < 12:
    s = commander()
    if not seen and "navigation mode: Return" in s: seen = True; log(f"      Return after {time.time() - t:.1f} s: {s}")
    if not server.alive(): break
    time.sleep(0.2)
check("PX4 returns", seen, commander()); check("the server ends", not server.alive(), f"after {time.time() - t:.1f} s, exit code {server.p.poll()}")
r = report("go_to", a, t); check("the call ends", not r.success, r.message); print(server.log()[-600:])
finish()
