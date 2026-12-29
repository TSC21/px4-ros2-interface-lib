# short
"""The server gets the cancel after it has sent the arm command and before PX4 reports the arming. After that it may not send a takeoff command, and a new takeoff has to work. It only passes if that moment was met"""
from common import *
from px4_msgs.msg import VehicleCommand
from px4_ros2_sdk import Vehicle

rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); commands = []; listen(px, VehicleCommand, "fmu/in/vehicle_command_mode_executor", lambda m: commands.append((time.time(), m.command, m.param1))); pilot("mode ext1"); time.sleep(1); hits = 0; refused = 0
for i in range(45):
    n, k, known = len(px.history), len(commands), []; a = v.takeoff(5); time.sleep(0.2 + 0.01 * (i % 25)); v._executor.create_task(lambda: a._goal_handle.cancel_goal_async().add_done_callback(lambda f: known.append(time.time()))); r = tuple(a.wait()); takeoffs = [x[0] for x in commands[k:] if x[1] == VehicleCommand.VEHICLE_CMD_NAV_TAKEOFF]
    arm = next((x[0] for x in commands[k:] if x[1] == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM and x[2] == 1), None); armed = next((x[0] for x in px.history[n:] if x[1]), None); hit = bool(known and arm and arm < known[0] and armed and known[0] < armed - 0.002); hits += hit
    if hit: check("no takeoff command after the cancel", not takeoffs, f"cancel {known[0] - arm:.3f} s after the arm command, armed {armed - known[0]:.3f} s later")
    b = v.takeoff(5); time.sleep(0.25); rb = tuple(b.wait()) if b.done() else "runs"; refused += rb != "runs"; log(f"  try {i + 1}: {r}, {'met' if hit else 'not met'}, a new takeoff: {rb}"); b.cancel(); b.wait(); time.sleep(0.3)
check("the new takeoff is not refused", refused == 0, f"{refused} of 45"); check("the moment was met 2 times", hits >= 2, f"{hits} of 45"); check("server alive", server.alive()); finish()
