"""The server dies on the ground while its mode is selected, and is started again: once at once, once after another mode was selected"""
from common import *
from px4_ros2_sdk import Vehicle

def entries(): return [l.split("External Mode ")[1].strip() for l in sh("px4-commander status").splitlines() if "External Mode " in l and "ROS 2 SDK" in l]
def select(entry): pilot("mode ext" + entry[0]); px.until("in charge", lambda: px.s.executor_in_charge > 0, 5, quiet=True); time.sleep(1)
def fly(name): r = report(name, v.takeoff(3)); check(f"{name}: it flies", r.success, r.message); check("land", r.success and v.land().wait().success); time.sleep(1)
rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1); log("      PX4 lists", entries())
server.kill(); server.p.wait(); server.start(); time.sleep(6); check("the new server stays", server.alive(), server.log()[-200:]); e = entries(); log("--- restarted while the dead mode is still selected. PX4 lists", e); check("two entries", len(e) == 2, str(e))
r = report("takeoff, nobody has selected anything", v.takeoff(3)); check("refused, and the message helps", ended(r, NOT_ACTIVE) and "listed twice" in r.message, r.message); pilot("arm"); time.sleep(2); check("PX4 does not arm in the dead mode", not px.armed, px.mode)
pilot("mode auto:loiter"); time.sleep(2); e = entries(); log("--- another mode is selected. PX4 lists", e); check("one entry", len(e) == 1, str(e)); select(e[0]); fly("from the entry that is left")
server.kill(); server.p.wait(); pilot("mode auto:loiter"); time.sleep(2); log("--- the server has died again, and another mode is selected before the restart. PX4 lists", entries()); server.start(); time.sleep(1); e = entries(); log("--- restarted. PX4 lists", e); check("one entry", len(e) == 1, str(e)); select(e[0]); fly("after another mode was selected")
finish()
