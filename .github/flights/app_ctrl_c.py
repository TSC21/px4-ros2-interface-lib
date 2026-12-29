# short
"""Ctrl-C on the application and on the command line client"""
from common import *
from px4_ros2_sdk import Vehicle

APP = "import rclpy\nfrom px4_ros2_sdk import Vehicle\nrclpy.init()\nv = Vehicle(rclpy.create_node('second_app'))\nprint('call', flush=True)\nprint(v.go_to(40, 0, 6).wait())\n"
rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(5)).success); time.sleep(1)
p = subprocess.Popen([sys.executable, "-c", APP], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True); time.sleep(5); log(f"      flying at {px.pos}, {px.speed:.1f} m/s"); p.send_signal(signal.SIGINT); log("APP: SIGINT"); out = p.communicate(timeout=20)[0]; log("      exit code", p.returncode, "| last line:", out.strip().splitlines()[-1])
check("the application ends", "KeyboardInterrupt" in out); check("the vehicle continues to the position", px.until("reached", lambda: px.pos[0] > 39, 40), str(px.pos))
p = subprocess.Popen("exec ros2 action send_goal /go_to px4_ros2_sdk_interfaces/action/GoTo '{north: 0, up: 6}'", shell=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True); px.until("under way", lambda: px.pos[0] < 28, 40); s = px.pos; p.send_signal(signal.SIGINT); log("CLI: SIGINT at", s); out = p.communicate(timeout=20)[0]; print(out); time.sleep(5)
check("the vehicle stops", px.speed < 0.3 and px.pos[0] > 5, str(px.pos)); check("land", report("land", v.land()).success); px.until("disarmed", lambda: not px.armed, 15)
finish()
