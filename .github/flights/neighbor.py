"""Used by neighbor_fastdds, neighbor_udp and neighbor_cyclone. A harmless ROS 2 program with one subscription dies beside the server in flight. How long does the server not answer PX4 then, and how long does PX4 not ask?"""
from common import *
from px4_msgs.msg import ArmingCheckRequest, GotoSetpoint
from px4_ros2_sdk import Vehicle

PROGRAM = """
import signal, sys, rclpy
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
rclpy.init(); node = rclpy.create_node("neighbor"); node.create_subscription(get_message(sys.argv[2]), sys.argv[1], lambda m: print("heard", flush=True), qos_profile_sensor_data)
try: rclpy.spin(node)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
"""

def run(name):
    rclpy.init(); node = rclpy.create_node("app"); px, server = Px4(), Server(); v = Vehicle(node); asked = pauses(px, ArmingCheckRequest, "fmu/out/arming_check_request"); answered = answers(px); pilot("mode ext1"); time.sleep(1); check("takeoff", report("takeoff", v.takeoff(8)).success); table = []
    position = "fmu/out/vehicle_local_position" + (f"_v{VehicleLocalPosition.MESSAGE_VERSION}" if VehicleLocalPosition.MESSAGE_VERSION else "")
    for what, topic, kind in (("a topic of the server", "fmu/in/goto_setpoint", "px4_msgs/msg/GotoSetpoint"), ("a topic of PX4", position, "px4_msgs/msg/VehicleLocalPosition")):
        for way, times in (("SIGKILL", 20), ("SIGINT", 10)):
            long_answers = []; long_questions = []; lost = 0; heard = 0
            for i in range(times):
                if px.s.executor_in_charge != 1 or px.s.failsafe: pilot("mode auto:loiter"); time.sleep(1.5); pilot("mode ext1"); time.sleep(1.5)
                v.go_to(15 * (i % 2), 0, 8); p = subprocess.Popen([sys.executable, "-c", PROGRAM, topic, kind], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True); limit = threading.Timer(15, p.kill); limit.start(); heard += p.stdout.readline().strip() == "heard"; limit.cancel(); time.sleep(0.7); asked(); answered(); n = len(px.history)
                p.send_signal(signal.SIGKILL if way == "SIGKILL" else signal.SIGINT); time.sleep(3); long_answers.append(answered()); long_questions.append(asked()); lost += any(h[4] or h[3] != 1 for h in px.history[n:]); p.stdout.close(); p.wait()
            table.append(f"{name} | {what} | {way} | {heard} of {times} | {max(long_answers):.2f} s | {sum(x > 0.7 for x in long_answers)} | {max(long_questions):.2f} s | {lost}"); log("     ", table[-1], "all:", " ".join(f"{x:.2f}" for x in long_answers)); check("the program had its subscription", heard == times, f"{heard} of {times}")
    print("| DDS | The program listens to | It ends by | Listened | Longest pause between two answers to PX4 | Pauses over 0.7 s | Longest pause between two questions of PX4 | PX4 gave the mode up |\n| --- | --- | --- | --- | --- | --- | --- | --- |"); [print(f"| {t} |") for t in table]
    if px.armed: pilot("mode auto:land"); px.until("disarmed", lambda: not px.armed, 90, quiet=True)
    finish()
