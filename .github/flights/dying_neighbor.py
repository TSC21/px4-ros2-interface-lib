#!/usr/bin/env python3
"""Does a ROS 2 process that dies make another one on the same computer stand still?

One process publishes on two topics 50 times per second and measures how long each call takes. Next to it, a second process
with two subscriptions and one publisher starts, hears the first one for half a second and ends, again and again: in an orderly way, by abort()
(like an exception that nobody catches), or by SIGKILL. It needs nothing but rclpy and std_msgs.

    python3 dying_neighbor.py 50                                          # 50 ends of each kind, with the DDS as installed
    FASTDDS_BUILTIN_TRANSPORTS=UDPv4 python3 dying_neighbor.py 50         # Fast DDS without shared memory (Jazzy and later)
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp python3 dying_neighbor.py 50    # Cyclone DDS
"""
import os, subprocess, sys, threading, time
import rclpy
from std_msgs.msg import String

NEIGHBOR = """
import os, sys, time, rclpy
from std_msgs.msg import String
rclpy.init(); node = rclpy.create_node("neighbor"); heard = []
for topic in ("a", "b"): node.create_subscription(String, topic, lambda m: heard.append(1), 10)
publisher = node.create_publisher(String, "c", 10); limit = time.monotonic() + 5; since = None
while time.monotonic() < limit and not (since and time.monotonic() - since > 0.5):  # Half a second after the first message
    publisher.publish(String(data="x" * 100)); rclpy.spin_once(node, timeout_sec=0.02); since = since or (time.monotonic() if heard else None)
print(len(heard), flush=True)
if sys.argv[1] == "abort": os.abort()
if sys.argv[1] == "SIGKILL": os.kill(os.getpid(), 9)
node.destroy_node(); rclpy.shutdown()
"""

rclpy.init(); node = rclpy.create_node("healthy"); publishers = [node.create_publisher(String, topic, 10) for topic in ("a", "b")]; node.create_subscription(String, "c", lambda m: None, 10); calls = []; stop = False
def work():
    """The healthy process. Each step is measured by itself"""
    message = String(data="y" * 100)
    while not stop:
        for name, call in (("publish", lambda: publishers[0].publish(message)), ("publish", lambda: publishers[1].publish(message)), ("spin_once", lambda: rclpy.spin_once(node, timeout_sec=0.0))):
            start = time.monotonic(); call(); calls.append((start, time.monotonic() - start, name))
        time.sleep(0.02)
thread = threading.Thread(target=work); thread.start(); time.sleep(2); times = int(sys.argv[1]) if len(sys.argv) > 1 else 20
name = f"{os.environ['ROS_DISTRO']}, {rclpy.get_rmw_implementation_identifier()}" + (", UDP only" if "UDP" in os.environ.get("FASTDDS_BUILTIN_TRANSPORTS", "") + os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE", "") else "")
print("| | The neighbor ends by | How often | Calls over 0.1 s | The longest one | In | When |\n| --- | --- | --- | --- | --- | --- | --- |", flush=True)
for way in ("orderly", "abort", "SIGKILL"):
    first = len(calls); deaf = 0; lives = []
    for i in range(times): began = time.monotonic(); r = subprocess.run([sys.executable, "-c", NEIGHBOR, way], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True); lives.append((began, time.monotonic())); deaf += not r.stdout.strip().isdigit() or int(r.stdout) == 0
    time.sleep(3); mine = calls[first:]; slow = [c for c in mine if c[1] > 0.1]; longest = max(mine, key=lambda c: c[1])
    when = [round(c[0] - a, 2) for c in slow for a, b in lives if a <= c[0] < b]; text = f"{min(when)} to {max(when)} s after the start of a neighbor, {len(slow) - len(when)} when none runs" if when else ""; text += f", {deaf} neighbors heard nothing" if deaf else ""
    print(f"| {name} | {way} | {times} | {len(slow)} ({', '.join(f'{c[1]:.2f} s' for c in slow[:8])}) | {longest[1]:.3f} s | {longest[2]} | {text} |", flush=True)
stop = True; thread.join(); rclpy.shutdown()
