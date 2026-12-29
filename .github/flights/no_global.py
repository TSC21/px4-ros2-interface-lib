# short
# model: sihsim_quadx_flow
"""Optical flow and no GPS: PX4 has a local position and no global one"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(wait=False), Server(); v = Vehicle(node); time.sleep(5)
log(f"      xy_valid={px.p.xy_valid} z_valid={px.p.z_valid} xy_global={px.p.xy_global} z_global={px.p.z_global} ref_alt={px.p.ref_alt}"); check("no global position", not px.p.xy_global)
pilot("mode ext1"); time.sleep(1); r = report("takeoff", v.takeoff(3)); check("takeoff refused before arming", ended(r, "Takeoff needs a global position") and not px.armed)
log("--- the pilot takes off by hand in Position mode"); px.stick = -1.0; time.sleep(1); pilot("mode posctl"); time.sleep(1); pilot("arm"); time.sleep(2); px.stick = 0.6; px.until("in the air", lambda: px.p.z < -3.0, 40); px.stick = 0.0; time.sleep(4); log(f"      {px.pos} {px.mode} xy_global={px.p.xy_global}")
pilot("mode ext1"); check("in charge", px.until("in charge", lambda: px.s.executor_in_charge == 1, 3)); time.sleep(4); check("holds", px.speed < 0.3 and px.mode == "EXTERNAL1", str(px.pos))
r = report("go_to", v.go_to(6, 0, 3)); check("go_to", r.success, str(px.pos))
a = v.go_to(30, 0, 3); time.sleep(3); s0 = px.speed; p = px.pos; a.cancel(); r = report("cancel", a); time.sleep(5); log(f"      from {s0:.1f} m/s at {p} to {px.pos}, {px.speed:.2f} m/s, {px.mode}"); check("cancel stops it", r.message == "Canceled" and px.speed < 0.3 and px.pos[0] < 25)
r = report("rtl", v.rtl()); check("rtl refused", ended(r, "PX4 refused to return")); time.sleep(3); check("holds", px.speed < 0.3 and px.mode == "EXTERNAL1", f"{px.pos} {px.mode}")
a = v.land(); time.sleep(2); a.cancel(); r = report("cancel land", a); time.sleep(4); check("holds", px.speed < 0.3 and px.armed, f"{px.pos} {px.mode}")
r = report("land", v.land()); px.until("disarmed", lambda: not px.armed, 20); check("it lands, or PX4 loses the position from optical flow at the touchdown and its failsafe ends the landing", (r.success or ended(r, "A failsafe took over")) and px.landed and not px.armed, r.message)
finish()
