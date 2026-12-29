"""go_to_global: position, height above home, values that are not valid"""
import math
from common import *
from px4_msgs.msg import VehicleGlobalPosition
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); g = []
px.node.create_subscription(VehicleGlobalPosition, "fmu/out/vehicle_global_position" + (f"_v{VehicleGlobalPosition.MESSAGE_VERSION}" if getattr(VehicleGlobalPosition, "MESSAGE_VERSION", 0) else ""), lambda m: g.append(m), QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
px.until("global position", lambda: g, 20); lat, lon, alt = g[-1].lat, g[-1].lon, g[-1].alt; log(f"      start {lat:.7f} {lon:.7f} {alt:.1f}")
pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(5)).success)
for n, e, h in ((30, 0, 8), (0, 25, 6), (-10, -10, 10)):
    la = lat + math.degrees(n / 6371000); lo = lon + math.degrees(e / 6371000 / math.cos(math.radians(lat)))
    r = report(f"go_to_global {n} m north, {e} m east, {h} m up", v.go_to_global(la, lo, h)); time.sleep(3)
    dn = math.radians(g[-1].lat - la) * 6371000; de = math.radians(g[-1].lon - lo) * 6371000 * math.cos(math.radians(la)); dh = g[-1].alt - alt - h
    check("there", r.success and math.hypot(dn, de) < 0.5 and abs(dh) < 0.5, f"error {dn:.2f} {de:.2f} {dh:.2f} m")
r = report("latitude and longitude 0", v.go_to_global(0, 0, 5)); check("refused", ended(r, "The latitude and longitude are not set"))
for name, la, lo in (("degrees times 1e7", lat * 1e7, lon * 1e7), ("radians", math.radians(lat), math.radians(lon)), ("no longitude", lat, 0), ("exchanged", lon, lat)):
    r = report(name, v.go_to_global(la, lo, 5)); check(f"refused: {name}", ended(r, "The position is more than 100 km from home"))
r = report("nan", v.go_to_global(float("nan"), lon, 5)); check("refused", ended(r, "The position and the heading have to be finite"))
check("land", report("land", v.land()).success); px.until("disarmed", lambda: not px.armed, 15)
finish()
