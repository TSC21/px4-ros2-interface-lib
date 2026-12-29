"""Vehicle has a thread that spins until a future is done. Who sets the result: another thread (the old way), or the executor itself as one of its tasks (as it is)? Does destroy() end, is the node gone from the ROS graph, and does a program end that does not clean up?"""
import os, shutil, subprocess, sys, tempfile, time

PACKAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../px4_ros2_sdk/px4_ros2_sdk"); NEW = "self._executor.create_task(self._stop.set_result, None)"; OLD = "self._stop.set_result(None)"
DESTROY = """
import sys, threading, time, rclpy
from px4_ros2_sdk import Vehicle
rclpy.init(); node = rclpy.create_node("app"); vehicle = Vehicle(node); time.sleep(1); start = time.monotonic()
thread = threading.Thread(target=vehicle.destroy, daemon=True); thread.start(); thread.join(8)
if thread.is_alive(): print("destroy() still waits after 8 s", flush=True); import os; os._exit(3)
took = time.monotonic() - start; time.sleep(1); print(f"destroy() took {took:.2f} s, nodes left: {node.get_node_names().count('app_vehicle')}", flush=True)
"""
PROGRAM = """
import rclpy
from px4_ros2_sdk import Vehicle
rclpy.init(); vehicle = Vehicle(rclpy.create_node("my_app")); print(vehicle.land().wait().message, flush=True)
"""
bad = 0
for way in ("old", "new"):
    folder = tempfile.mkdtemp(); shutil.copytree(PACKAGE, f"{folder}/px4_ros2_sdk"); f = f"{folder}/px4_ros2_sdk/__init__.py"; s = open(f).read(); assert s.count(NEW) == 1
    if way == "old": open(f, "w").write(s.replace(NEW, OLD))
    env = {**os.environ, "PYTHONPATH": folder + ":" + os.environ["PYTHONPATH"]}
    for name, code, limit in (("destroy()", DESTROY, 30), ("the end of a program", PROGRAM, 20)):
        for i in range(5):
            t = time.monotonic()
            try: r = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True, timeout=limit); text = f"exit code {r.returncode} after {time.monotonic() - t:.1f} s, said: {r.stdout.strip()} {r.stderr.strip()[-150:]}"; ok = r.returncode == 0 and "left: 1" not in r.stdout
            except subprocess.TimeoutExpired as e: text = f"HANGS, stopped after {limit} s, said: {(e.stdout or b'').decode().strip()}"; ok = False
            print(f"{os.environ['ROS_DISTRO']} | {way} way | {name} | {'ok' if ok else 'BAD'} | {text}", flush=True); bad += way == "new" and not ok
sys.exit(1 if bad else 0)
