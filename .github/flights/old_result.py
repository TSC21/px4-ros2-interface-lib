# short
# params: MPC_TKO_SPEED=1
"""A land is about to end when a new takeoff is accepted, which waits 0.2 s before it sends anything. The end of the old land may not count for the new takeoff: without the guard it would report success 10 s later at about half the height, or as soon as PX4 disarms, which it does 2 s after a landing if the vehicle has not left the ground. It only passes if PX4 reported the end of the landing in that time"""
from common import *
from px4_msgs.msg import ModeCompleted, VehicleCommand
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); done = []; commands = []; listen(px, ModeCompleted, "fmu/out/mode_completed", lambda m: done.append((time.time(), m.nav_state)))
listen(px, VehicleCommand, "fmu/in/vehicle_command_mode_executor", lambda m: commands.append((time.time(), m.command))); pilot("mode ext1"); time.sleep(1); hits = tries = 0; ground = px.p.z
while hits < 2 and tries < 30:
    check("takeoff", v.takeoff(1.5).wait().success); v.land(); px.until("almost landed", lambda: px.l.maybe_landed, 30, quiet=True); time.sleep(0.07 * (tries % 9)); tries += 1; k = len(commands); a = v.takeoff(14); t = time.time(); time.sleep(0.7)
    sent = next((x[0] for x in commands[k:] if x[1] == VehicleCommand.VEHICLE_CMD_NAV_TAKEOFF), None); end = next((x[0] for x in done if x[1] == 18 and x[0] > t - 0.05), None); hit = bool(sent and end and end < sent); hits += hit
    log(f"  try {tries}: the end of the landing came {end - t:.2f} s after the answer," if end else f"  try {tries}: no end of the landing,", f"the takeoff command {sent - t:.2f} s after it:" if sent else "no takeoff command:", "met" if hit else "not met")
    if not hit: a.cancel(); a.wait(); time.sleep(0.5); v.land().wait(); time.sleep(0.5); continue
    r = a.wait(); h = ground - px.p.z; log(f"      {tuple(r)} at {h:.1f} m"); check("success only at the height", not r.success or h > 13, f"{r.message} at {h:.1f} m"); time.sleep(0.5)
    if px.armed: v.land().wait(); time.sleep(0.5)
    if not r.success: pilot("mode auto:loiter"); time.sleep(0.6); pilot("mode ext1"); time.sleep(0.6)  # After a disarm the pilot has to agree again
check("the moment was met 2 times", hits == 2, f"{hits} of {tries}"); check("server alive", server.alive()); finish()
