"""Flies square_app.py, a program that only uses what the user page says. Once with the mode selected before, once with the mode selected while it already runs, once with Ctrl-C on the way and the way to land then that the page gives"""
import os, shutil, tempfile
from common import *

folder = tempfile.mkdtemp(); shutil.copy("square_app.py", folder); rclpy.init(); px, server = Px4(), Server(); track = []
def follow():
    while True: track.append(px.pos); time.sleep(0.1)
threading.Thread(target=follow, daemon=True).start()
page = open(next(p for p in ("../../px4_ros2_sdk/README.md", "/work/finalwt/px4_ros2_sdk/README.md") if os.path.exists(p))).read(); start = re.search(r"`(rclpy\.init\(signal_handler_options=[^`]+\))`", page).group(1); source = open("square_app.py").read(); assert source.count("rclpy.init()") == 1; open(f"{folder}/with_ctrl_c.py", "w").write(source.replace("rclpy.init()", start))
def app(program="square_app.py"): out = open(f"{folder}/out.txt", "w"); return subprocess.Popen(["python3", program], cwd=folder, stdout=out, stderr=subprocess.STDOUT, env={**os.environ, "PYTHONUNBUFFERED": "1"})
def said(): return open(f"{folder}/out.txt").read()
def near(n, e): return min(((p[0] - n) ** 2 + (p[1] - e) ** 2) ** 0.5 for p in track if p[2] > 4)
for name, late in (("the mode is selected before", False), ("the mode is selected while the program runs", True)):
    pilot("mode auto:loiter"); time.sleep(1); track.clear()
    if not late: pilot("mode ext1"); time.sleep(1)
    p = app()
    if late: px.until("it asks for the mode", lambda: "Please select" in said(), 20); time.sleep(1); pilot("mode ext1")
    ended_ok = px.until("", lambda: p.poll() is not None, 200, quiet=True); print(said()[-1500:]); corners = [round(near(n, e), 1) for n, e in ((10, 0), (10, 10), (0, 10), (0, 0))]; log(f"--- {name}: exit code {p.poll()}, distance to the four corners {corners}, now {px.pos}, armed={px.armed}")
    check(f"{name}: the program ends", ended_ok and p.returncode == 0); check("it was at the four corners", max(corners) < 0.7, str(corners)); check("it has landed where it started", not px.armed and abs(px.pos[0]) < 1 and abs(px.pos[1]) < 1, str(px.pos)); time.sleep(2)
log("--- Ctrl-C, with", start); p = app("with_ctrl_c.py"); px.until("on the way to a corner", lambda: "corner 10, 10" in said(), 90); time.sleep(1); s = px.pos; p.send_signal(signal.SIGINT); log("Ctrl-C at", s); px.until("the program ends", lambda: p.poll() is not None, 60); print(said()[-900:]); check("Ctrl-C lands", p.poll() == 0 and not px.armed and px.landed, f"{px.pos}, exit code {p.poll()}")
finish()
