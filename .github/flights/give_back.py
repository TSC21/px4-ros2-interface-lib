"""After a takeover the application stays out until the pilot has given the vehicle back: by selecting the mode again, or by arming by hand in it. Also when he stepped in during a failsafe, and after a landing by a failsafe alone"""
# params: COM_MODE_ARM_CHK=0 COM_RC_IN_MODE=1 COM_RC_LOSS_T=0.5 NAV_RCL_ACT=2 COM_FAIL_ACT_T=1 RTL_RETURN_ALT=6 RTL_DESCEND_ALT=5 RTL_LAND_DELAY=0
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); px.stick = 0.0; time.sleep(1); pilot("mode ext1"); time.sleep(1)
def down(): px.until("landed and disarmed", lambda: not px.armed, 90)
def locked(name):
    for i, wait in enumerate((0.0, 0.7, 2.0)):
        time.sleep(wait); r = v.takeoff(3).wait(); check(f"{name}: refused {i + 1}", not r.success and not px.armed, str(tuple(r)))
        if px.armed: pilot("mode auto:land"); down(); return False
    check(f"{name}: the reason is the pilot", r.reason == 4 and "Select another mode" in r.message, str(tuple(r))); return True
def flies(name): r = v.takeoff(3).wait(); check(f"{name}: the application may fly again", r.success, str(tuple(r))); return r.success
check("takeoff", report("takeoff", v.takeoff(3)).success)
log("--- Land by the pilot, then he selects another mode and the SDK's mode again"); pilot("mode auto:land"); down(); locked("after Land"); pilot("mode posctl"); time.sleep(0.6); pilot("mode ext1"); time.sleep(0.6); flies("selected again")
log("--- Land by the pilot, then he arms by hand in the mode"); pilot("mode auto:land"); down(); locked("after Land"); pilot("arm"); time.sleep(0.8); log("      armed by hand:", px.armed, px.mode); flies("armed by hand")
log("--- the pilot disarms by command at the touchdown (two states, one after the other)"); pilot("mode auto:land"); px.until("touchdown", lambda: px.landed, 60); n = len(px.history); pilot("disarm"); down(); time.sleep(0.5); log("      states:", [h[1:] for h in px.history[n:]]); locked("after Land and a disarm by command"); pilot("mode auto:loiter"); time.sleep(0.6); pilot("mode ext1"); time.sleep(0.6); flies("selected again")
log("--- the pilot selects Land and disarms in the same moment, just above the ground"); v.land(); px.until("low", lambda: px.pos[2] < 0.6, 30); n = len(px.history); pilot("mode auto:land"); pilot("disarm -f"); down(); time.sleep(0.5); log("      states:", [h[1:] for h in px.history[n:]]); locked("after Land and a disarm in one moment"); pilot("mode auto:loiter"); time.sleep(1); pilot("mode ext1"); time.sleep(0.6); flies("selected again")
log("--- in the air: Land by the pilot, and at 1.5 m he selects the mode again"); pilot("mode auto:land"); px.until("low", lambda: px.pos[2] < 1.8, 30); pilot("mode ext1"); time.sleep(1.0); r = report("go_to", v.go_to(3, 0, 4)); check("given back in the air", r.success)
log("--- the radio is lost, the vehicle returns, the pilot has his radio again and lands it himself"); v.go_to(12, 0, 4).wait(); px.stick = None; px.until("failsafe", lambda: px.s.failsafe, 5); time.sleep(2); px.stick = 0.0; time.sleep(0.5); pilot("mode auto:land"); time.sleep(0.7); log(f"      {px.mode} failsafe={px.s.failsafe} in charge {px.s.executor_in_charge}"); down(); locked("stepped in during a failsafe"); pilot("mode posctl"); time.sleep(0.6); pilot("mode ext1"); time.sleep(0.6); flies("selected again")
log("--- the radio is lost, the vehicle returns and lands alone"); px.stick = None; px.until("failsafe", lambda: px.s.failsafe, 5); down(); px.stick = 0.0; time.sleep(1.5); log(f"      {px.mode} in charge {px.s.executor_in_charge}"); locked("after a landing by a failsafe"); pilot("mode auto:loiter"); time.sleep(0.6); pilot("mode ext1"); time.sleep(0.6); flies("selected again")
if px.armed: pilot("mode auto:land"); down()
check("server alive", server.alive()); finish()
