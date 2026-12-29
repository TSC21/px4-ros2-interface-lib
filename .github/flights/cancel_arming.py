# short
"""The server gets a cancel, a land or an rtl after it has sent the arm command and before it knows that PX4 has armed. No takeoff command may follow, the motors have to stop before the canceled call ends, and a new takeoff has to work. The server gets the status 0.3 s late (PX4 holds one back for up to 0.2 s, and the way takes time too), so that this moment is met"""
import collections
from common import *
from px4_ros2_sdk import Vehicle

LATE = 0.3; rclpy.init(); node = rclpy.create_node("app"); px = Px4(); server = Server(arguments=late_status(px, LATE)); v = Vehicle(node); commands = []; listen(px, VehicleCommand, "fmu/in/vehicle_command_mode_executor", lambda m: commands.append((time.time(), m.command, m.param1))); pilot("mode ext1"); time.sleep(1); hits = collections.Counter(); refused = 0
for i in range(60):
    name = ("cancel", "land", "rtl")[i % 3]; n, k, known = len(px.history), len(commands), []; a = v.takeoff(5); time.sleep(0.2 + 0.012 * (i // 3))
    if name == "cancel":  # The program calls the next takeoff as soon as the canceled one has ended
        v._executor.create_task(lambda: a._goal_handle.cancel_goal_async().add_done_callback(lambda f: known.append(time.time()))); r = tuple(a.wait()); still_on = px.armed; b = v.takeoff(5); time.sleep(0.15); rb = tuple(b.wait()) if b.done() else "runs"; refused += rb != "runs"; b.cancel(); b.wait()
    else: b = getattr(v, name)(); known.append(time.time()); r = tuple(b.wait()); rb = ""; still_on = not px.until(f"motors off after {name}", lambda: not px.armed or not any(x[1] for x in px.history[n:]), 2, quiet=True)
    time.sleep(0.5); takeoffs = [x[0] for x in commands[k:] if x[1] == VehicleCommand.VEHICLE_CMD_NAV_TAKEOFF]; arm = next((x[0] for x in commands[k:] if x[1] == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM and x[2] == 1), None); armed = next((x[0] for x in px.history[n:] if x[1]), None)
    hit = bool(known and arm and arm < known[0] and armed and known[0] < armed + LATE - 0.01); hits[name] += hit; log(f"  try {i + 1}: {name} {r}, {'met' if hit else 'not met'}{', a new takeoff: ' + str(rb) if rb else ''}")
    if hit: check(f"no takeoff command after the {name}", not takeoffs, f"{name} {known[0] - arm:.3f} s after the arm command, the server knows of the arming {armed + LATE - known[0]:.3f} s later"); check(f"motors off after the {name}", not still_on and not px.armed)
    if px.armed: pilot("disarm -f"); time.sleep(0.6); select_again()
check("the new takeoff is not refused", refused == 0, f"{refused} of 20"); check("each moment was met at least 3 times", min(hits[x] for x in ("cancel", "land", "rtl")) >= 3, str(dict(hits))); check("server alive", server.alive()); finish()
