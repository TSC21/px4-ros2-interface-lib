# short
# params: COM_RC_IN_MODE=1 MAN_KILL_GEST_T=1 MAN_OVERRIDE_SPD=-1
"""The kill switch in the middle of a go_to. It is requested with the kill gesture of the sticks, which sends the same request as the switch. The takeover by the sticks is off, so that the mode is still active"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); px.stick = 0.0; time.sleep(1); pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(10)).success); a = v.go_to(60, 0, 10); time.sleep(3)
check("the mode flies", px.mode == "EXTERNAL1" and not a.done(), f"{px.mode} {px.pos}"); z = px.pos[2]; px.roll, px.pitch, px.yaw, px.stick = 1.0, -1.0, -1.0, -1.0; t = time.time(); falls = px.until("it falls", lambda: px.pos[2] < z - 2, 6, quiet=True); check("the motors stop, about 1 s after the gesture has begun", falls and time.time() - t < 3, f"{z} m to {px.pos[2]} m after {time.time() - t:.2f} s, still in {px.mode}")
px.until("disarmed", lambda: not px.armed, 15); px.roll = px.pitch = px.yaw = px.stick = 0.0; r = report("go_to", a, t); check("the call has ended", not r.success and r.reason in (4, 5, 6), r.message); r = v.takeoff(3).wait(); time.sleep(1); check("no program can start the motors after it", not r.success and not px.armed, r.message); finish()
