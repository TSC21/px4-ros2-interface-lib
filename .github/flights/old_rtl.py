# short
# params: RTL_RETURN_ALT=15
# env: FASTDDS_BUILTIN_TRANSPORTS=UDPv4
"""The server stands still in the air for about a second while an rtl waits: once with an application that is still there, once with one that has ended. Over the network code, as from another computer: in shared memory the goal of a dead application can get lost after a second"""
from common import *
from px4_ros2_sdk import Vehicle

APP = "import os, threading, time, rclpy\nfrom px4_ros2_sdk import Vehicle\nrclpy.init()\nv = Vehicle(rclpy.create_node('short_app'))\nprint('connected', tuple(v.go_to(30, 0, 5).wait()), flush=True)\ninput()\nthreading.Thread(target=v.rtl, daemon=True).start()\ntime.sleep(0.5)\nos._exit(0)\n"
rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1)
flown = 0
def given_up(): return open(f"{LOG}/px4.log", errors="replace").read().count("flagging unresponsive")
def ready():
    """Brings the vehicle to 30 m north and 5 m up, with the server in charge"""
    if px.s.executor_in_charge != 1 or px.s.failsafe: pilot("mode auto:loiter"); time.sleep(1.5); pilot("mode ext1"); time.sleep(1)
    if not px.armed or px.landed: check("takeoff", report("takeoff", v.takeoff(5)).success)
    check("go_to", report("go_to", v.go_to(30, 0, 5)).success); time.sleep(1)
for gap, ended_app in ((0.9, False), (0.9, True), (1.05, False), (1.05, True), (1.2, False)):
    if True:
        ready(); box = []
        if ended_app: p = subprocess.Popen([sys.executable, "-c", APP], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True); log("      the short application:", p.stdout.readline().strip()); time.sleep(1)
        n = len(px.history); z = px.pos[2]; before = given_up(); server.kill(signal.SIGSTOP); t = time.time()
        if ended_app: p.stdin.write("\n"); p.stdin.flush()
        else: threading.Thread(target=lambda: box.append(v.rtl())).start()
        time.sleep(gap - (time.time() - t)); gone = ended_app and p.poll() is not None; server.kill(signal.SIGCONT); top = z; t = time.time()
        while time.time() - t < 8: top = max(top, px.pos[2]); time.sleep(0.05)
        h = [(round(x[0] - t, 2), x[2], f"in_charge={x[3]}", f"failsafe={x[4]}") for x in px.history[n:]]; ours = any(x[2] == "AUTO_RTL" and x[3] == 1 for x in px.history[n:])
        log(f"  {gap} s, the application {'has ended (' + str(gone) + ')' if ended_app else 'is still there'}: {tuple(box[0].wait()) if box and box[0].done() else ('runs' if box else '')} rtl flown by the server: {ours}, highest {top:.1f} m, {h}")
        if given_up() > before:  # PX4 asks every 0.3 s. After four questions without an answer it gives the mode up, and takes it back with the next answer
            log("      PX4 had given the mode up for a moment"); check(f"the application is told ({gap} s)", ended_app or (box[0].done() and box[0].wait().reason in (5, 7, 8)))
        else: flown += ours; check(f"the vehicle returns, the application {'has ended' if ended_app else 'is still there'} ({gap} s)", ours)
        if box and not box[0].done(): box[0].cancel()
        time.sleep(1.5)
check("at least 2 returns after a pause", flown >= 2, f"{flown} of 5"); report("land", v.land()); finish()
