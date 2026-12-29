"""Runs the lines of the user page exactly as they are printed, in an empty folder: the server, the mode, the script, the three shell commands"""
import re, tempfile
from common import *

page = next(p for p in ("../../px4_ros2_sdk/README.md", "/work/finalwt/px4_ros2_sdk/README.md") if os.path.exists(p)); text = open(page).read()
script = re.findall(r"```python\n(.*?)```", text, re.S)[0]; start, actions = re.findall(r"```sh\n(.*?)```", text, re.S)[:2]
rclpy.init(); px = Px4(); home = px.pos; folder = tempfile.mkdtemp(); log("in the empty folder", folder)

log("$", start.strip()); out = open(f"{LOG}/server.log", "w"); server = subprocess.Popen(["bash", "-c", start], cwd=folder, stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
check("the server says what to do", px.until("ready", lambda: "Ready, select the mode 'ROS 2 SDK'" in open(f"{LOG}/server.log").read(), 20), open(f"{LOG}/server.log").read().strip())
mode = [l for l in sh("px4-commander status").splitlines() if "External Mode 1" in l]; log("commander status:", mode); check("the mode is listed as the page says", len(mode) == 1 and "ROS 2 SDK" in mode[0]); pilot("mode ext1"); time.sleep(1)

top = [0.0, 0.0]
def follow():
    while True: top[0] = max(top[0], px.pos[2]); top[1] = max(top[1], px.pos[0]); time.sleep(0.05)
threading.Thread(target=follow, daemon=True).start()
open(f"{folder}/my_app.py", "w").write(script); log("$ python3 my_app.py"); r = subprocess.run(["python3", "my_app.py"], cwd=folder, capture_output=True, text=True, timeout=300); print(r.stdout + r.stderr)
check("the script ends without an error", r.returncode == 0 and not r.stderr, f"exit code {r.returncode}"); check("it prints four times what the page says", r.stdout.count("Result(reason=1, message='Success')") == 4 and "# Result(reason=1, message='Success')" in script)
check("the vehicle was 5 m up and 10 m north, and has landed where it started", 4.3 < top[0] < 6 and 9.3 < top[1] < 11 and px.landed and not px.armed and abs(px.pos[0]) < 1, f"highest {top[0]} m, {top[1]} m north, now {px.pos}")

time.sleep(2)
for line, done in zip(actions.strip().splitlines(), (lambda: px.pos[2] > home[2] + 4.3, lambda: px.pos[2] > 4.3 and 9 < px.pos[0] < 11, lambda: not px.armed)):
    r = subprocess.run(["bash", "-c", line], cwd=folder, capture_output=True, text=True, timeout=120); log("$", line, "->", re.findall(r"(?:reason|message|status): .*", r.stdout), r.stderr.strip()[-200:]); check("it succeeds and the vehicle does it", r.returncode == 0 and "SUCCEEDED" in r.stdout and done(), str(px.pos))
os.killpg(server.pid, signal.SIGINT); check("Ctrl-C ends the server", px.until("the server has ended", lambda: server.poll() is not None, 10), f"exit code {server.poll()}")
finish()
