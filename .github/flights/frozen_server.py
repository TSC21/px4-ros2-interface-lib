# short
"""The server does not run for 9 s (SIGSTOP) while a takeoff is sent. Once the application stays, once it has already ended"""
from common import *
from px4_ros2_sdk import Vehicle

APP = "import rclpy\nfrom px4_ros2_sdk import Vehicle\nrclpy.init()\nv = Vehicle(rclpy.create_node('short_app'))\nprint('connected', tuple(v.land().wait()), flush=True)\ninput()\nprint(tuple(v.takeoff(5).wait()))\n"
rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node)

def after(name, n):
    """What the vehicle does in the 15 s after the server runs again"""
    server.kill(signal.SIGCONT); time.sleep(15); h = [(round(x[0] - T0, 1), *x[1:]) for x in px.history[n:]]; log(f"      {name}:", h)
    check(f"{name}: nothing flies", px.landed and not px.armed and not any(x[2] == "AUTO_TAKEOFF" for x in h), str(px.pos)); check(f"{name}: the motors have not started", not any(x[1] for x in h)); on = [x[0] for x in h if x[1]]; log(f"      {name}: armed for {next(x[0] for x in h if x[0] > on[0] and not x[1]) - on[0] if on and not h[-1][1] else 0} s")

pilot("mode ext1"); time.sleep(1); n = len(px.history); server.kill(signal.SIGSTOP); t = time.time(); r = report("takeoff while the server does not run", v.takeoff(5), t); check("the application is told", ended(r, "The server does not respond"))
time.sleep(3); after("the application stays", n); log("      server alive:", server.alive()); print(server.log()[-900:])
server.kill(); server.p.wait(); pilot("mode auto:loiter"); time.sleep(22); server.start(); time.sleep(1); select_sdk(px); check("in charge", px.until("in charge", lambda: px.s.executor_in_charge > 0, 5)); time.sleep(1)
p = subprocess.Popen([sys.executable, "-c", APP], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True); log("      the short application:", p.stdout.readline().strip()); n = len(px.history); server.kill(signal.SIGSTOP); out = p.communicate("\n", timeout=60)[0]; log("      the short application:", out.strip(), "exit code", p.returncode); time.sleep(2)
after("the application has ended", n); print(server.log()[-900:]); server.kill()
finish()
