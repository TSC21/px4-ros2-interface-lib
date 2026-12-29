"""The pilot takes over and lands with Land, Return and by hand in Position mode. The application is a script that tries again until its takeoff works. Is the vehicle armed again behind the pilot's back?"""
# params: COM_MODE_ARM_CHK=0
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1); running = threading.Event(); stop = threading.Event()
def application():
    """What many people write"""
    while not stop.is_set():
        running.wait()
        if not v.takeoff(4).wait().success: time.sleep(1.0); continue
        v.go_to(15, 0, 4).wait(); v.go_to(0, 0, 4).wait()
threading.Thread(target=application, daemon=True).start()
for name, mode in (("Land", "auto:land"), ("Return", "auto:rtl"), ("Position, by hand", "posctl")):
    running.set(); px.until("in the air", lambda: px.armed and px.pos[2] > 3, 60); time.sleep(3); px.stick = 0.0; time.sleep(0.3); pilot(f"mode {mode}"); time.sleep(1); log(f"--- the pilot has taken over with {name}: {px.mode}, in charge {px.s.executor_in_charge}")
    if mode == "posctl": px.stick = -0.7
    px.until("landed and disarmed", lambda: not px.armed, 90, quiet=True) or pilot("disarm"); px.stick = 0.0; t = time.time(); log(f"      on the ground: {px.mode}, in charge {px.s.executor_in_charge}. The pilot walks up to it")
    again = px.until("ARMED AGAIN BY THE APPLICATION", lambda: px.armed, 20, quiet=True); check(f"after a landing with {name} the application cannot arm", not again, f"{time.time() - t:.1f} s after the disarm")
    running.clear()
    if px.armed: pilot("mode posctl"); px.stick = -0.7; px.until("", lambda: not px.armed, 60, quiet=True) or pilot("disarm -f"); px.stick = 0.0
    time.sleep(1); r = v.takeoff(4).wait(); log(f"      before he gives it back: {tuple(r)}"); check("the reason is PILOT, or another mode is active", r.reason in (4, 8)); pilot("mode auto:loiter"); time.sleep(1); pilot("mode ext1"); time.sleep(1)
stop.set(); running.set(); finish()
