# short
# env: FASTDDS_BUILTIN_TRANSPORTS=UDPv4
"""The server does not run for some seconds (SIGSTOP) while a takeoff is sent. Once the application stays, and six times it is killed before the server runs again. It only counts if the server has got the goal of the dead application. That happens over the network code, as from another computer. In shared memory the goal gets lost when the server stands still for longer than a second"""
from common import *
from px4_ros2_sdk import Vehicle

from action_msgs.msg import GoalStatusArray
from rclpy.qos import qos_profile_action_status_default

APP = "import os, threading, time, rclpy\nfrom px4_ros2_sdk import Vehicle\nrclpy.init()\nv = Vehicle(rclpy.create_node('short_app'))\nprint('connected', tuple(v.land().wait()), flush=True)\ninput()\nthreading.Thread(target=v.takeoff, args=(5,), daemon=True).start()\ntime.sleep(0.5)\nos._exit(0)\n"
rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node)

def after(name, n):
    """What the vehicle does in the 8 s after the server runs again"""
    server.kill(signal.SIGCONT); time.sleep(8); h = [(round(x[0] - T0, 1), *x[1:]) for x in px.history[n:]]; log(f"      {name}:", h)
    check(f"{name}: nothing flies", px.landed and not px.armed and not any(x[2] == "AUTO_TAKEOFF" for x in h), str(px.pos)); check(f"{name}: the motors have not started", not any(x[1] for x in h)); on = [x[0] for x in h if x[1]]; log(f"      {name}: armed for {next(x[0] for x in h if x[0] > on[0] and not x[1]) - on[0] if on and not h[-1][1] else 0} s")

pilot("mode ext1"); time.sleep(1); n = len(px.history); server.kill(signal.SIGSTOP); t = time.time(); r = report("takeoff while the server does not run", v.takeoff(5), t); check("the application is told", ended(r, "The server does not respond"))
time.sleep(3); after("the application stays", n); log("      server alive:", server.alive()); print(server.log()[-900:])
goals = set(); px.node.create_subscription(GoalStatusArray, "takeoff/_action/status", lambda m: goals.update(bytes(s.goal_info.goal_id.uuid) for s in m.status_list), qos_profile_action_status_default); arrived = 0
for i in range(6):
    if i % 3 == 0:  # PX4 only takes a mode back three times after it did not answer
        server.kill(); server.p.wait(); pilot("mode auto:loiter"); time.sleep(6); server.start(); time.sleep(1); select_sdk(px); check("in charge", px.until("in charge", lambda: px.s.executor_in_charge > 0, 5)); time.sleep(1)
    p = subprocess.Popen([sys.executable, "-c", APP], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True); log("      the short application:", p.stdout.readline().strip()); known = len(goals); n = len(px.history); server.kill(signal.SIGSTOP); t = time.time(); p.stdin.write("\n"); p.stdin.flush(); p.wait(); time.sleep(max(0.0, 5 - (time.time() - t)))
    log(f"      the application has ended ({p.returncode})"); after("the application has ended", n); came = len(goals) > known; arrived += came; log(f"      the server has got the goal: {came}")
    if px.armed: pilot("mode auto:land"); px.until("disarmed", lambda: not px.armed, 60, quiet=True); pilot("mode auto:loiter"); time.sleep(1); pilot("mode ext1"); time.sleep(1)
check("the server has got the goal of the dead application at least 3 times", arrived >= 3, f"{arrived} of 6"); print(server.log()[-900:]); server.kill()
finish()
