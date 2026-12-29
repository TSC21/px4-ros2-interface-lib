"""The pilot lands with Land and disarms at the touchdown. PX4 goes back to the mode of the SDK by itself, but the server hears of it 0.5 s late, as over a bad link. It must not take that for the pilot's selection"""
from common import *
from px4_ros2_sdk import Vehicle

state = {"away": False, "met": 0}
def delay(m):
    """The first disarmed status outside of the mode arrives at once, the one with the mode of the SDK waits"""
    if m.arming_state == VehicleStatus.ARMING_STATE_ARMED: state["away"] = False
    elif m.executor_in_charge == 0: state["away"] = True
    elif state["away"]: state["away"] = False; state["met"] += 1; return 0.5
    return 0.0
rclpy.init(); node = rclpy.create_node("app"); px = Px4(); server = Server(arguments=late_status(px, delay)); v = Vehicle(node); pilot("mode ext1"); time.sleep(1); met = 0
for i in range(4):
    if not check("takeoff", report("takeoff", v.takeoff(3)).success): break
    pilot("mode auto:land"); px.until("touchdown", lambda: px.landed, 60); before = state["met"]; n = len(px.history); pilot("disarm"); px.until("disarmed", lambda: not px.armed, 10); time.sleep(1.5); met += state["met"] - before; log("      states:", [h[1:] for h in px.history[n:]], "the second one late:", state["met"] - before)
    r = v.takeoff(3).wait(); time.sleep(0.5); check("a program cannot arm after the pilot's landing", ended(r, PILOT_NEEDED) and not px.armed, str(tuple(r)))
    if px.armed: pilot("mode auto:land"); px.until("landed and disarmed", lambda: not px.armed, 90)
    pilot("mode auto:loiter"); time.sleep(1.2); pilot("mode ext1"); time.sleep(1.2)
check("the late message came at least 3 times", met >= 3, f"{met} of 4"); check("server alive", server.alive()); finish()
