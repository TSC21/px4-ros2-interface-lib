# short
"""The vehicle is disarmed by force in the moment in which a takeoff has armed it. The goal has to end, and nothing may fly when the pilot arms by hand later. It only passes if that moment was met"""
from common import *
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); pilot("mode ext1"); time.sleep(1); unseen = seen = left = 0
def disarm_often(stop):
    while not stop.is_set(): subprocess.run(["px4-commander", "disarm", "-f"], stdout=subprocess.DEVNULL); time.sleep(0.04)  # not faster, PX4 loses commands in a flood
for i in range(16):
    n = len(px.history); stop = threading.Event(); th = threading.Thread(target=disarm_often, args=(stop,)); a = v.takeoff(5); th.start(); px.until("", lambda: a.done(), 4, quiet=True); stop.set(); th.join(); time.sleep(1)
    h = px.history[n:]; armed = any(x[1] for x in h); sat = sum(not x[1] and x[2] == "AUTO_TAKEOFF" for x in h); r = tuple(a.wait()) if a.done() else "STILL RUNS"
    unseen += r[0] == 6 and not armed; seen += r[0] == 6 and armed; left += sat > 0; log(f"  try {i + 1}: {r}, armed was seen on ROS: {armed}, disarmed in Takeoff: {sat}, now {px.mode} armed={px.armed}")
    check("the takeoff has ended", a.done()); pilot("arm"); time.sleep(2.5); check("nothing flies when the pilot arms", px.landed and px.mode == "EXTERNAL1", f"{px.mode} {px.pos}"); pilot("disarm -f"); time.sleep(0.6)
log(f"  disarmed before ROS saw the arming: {unseen}, after it: {seen}, PX4 was left in Takeoff: {left}, of 16"); check("the moment was met at least 3 times", unseen + seen >= 3 and unseen > 0, f"{unseen} + {seen}"); r = report("a normal takeoff after all this", v.takeoff(3)); check("takeoff", r.success); check("land", v.land().wait().success)
finish()
