"""Scripts end without an error, with and without rclpy.shutdown(), and calls work in callbacks of a node that spins"""
from common import *

HEAD = "import rclpy\nfrom px4_ros2_sdk import Vehicle\nrclpy.init()\nnode = rclpy.create_node('my_app')\nvehicle = Vehicle(node)\n"
SCRIPTS = {
    "without shutdown": HEAD + "print(vehicle.takeoff(5).wait())\n",
    "with shutdown": HEAD + "print(vehicle.takeoff(5).wait())\nrclpy.shutdown()\n",
    "in a callback": HEAD + "def fly():\n    print(vehicle.takeoff(5).wait())\n    raise SystemExit\nnode.create_timer(0.1, fly)\nrclpy.spin(node)\n",
    "not waited for": HEAD + "vehicle.takeoff(5)\n",
    "while it runs": HEAD + "task = vehicle.go_to(0, 0, 5)\nimport time\ntime.sleep(1)\n",
    "from a thread": HEAD + "import threading\nt = threading.Thread(target=lambda: print(vehicle.takeoff(5).wait()))\nt.start()\nrclpy.spin_until_future_complete(node, rclpy.task.Future(), timeout_sec=2)\nt.join()\nrclpy.shutdown()\n",
}
rclpy.init(); px, server = Px4(), Server()
for name, script in SCRIPTS.items():
    codes = []; n = server.log().count("Rejecting")
    for _ in range(10):
        p = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, timeout=60); codes.append(p.returncode)
        if p.returncode or "Traceback" in p.stderr or "rror" in p.stderr: log(name, p.returncode, p.stdout[-300:], p.stderr[-800:])
    check(name, codes == [0] * 10, f"exit codes {codes}, last output {p.stdout.strip()!r}"); time.sleep(0.5); check("every call has reached the server", server.log().count("Rejecting") - n == 10, server.log().count("Rejecting") - n)
p = subprocess.run([sys.executable, "-c", HEAD + "print(sorted(node.get_node_names_and_namespaces()))", "--ros-args", "-r", "__node:=renamed", "-r", "__ns:=/drone1"], capture_output=True, text=True); log("names with a launch file's arguments:", p.stdout.strip(), p.stderr[-300:])
finish()
