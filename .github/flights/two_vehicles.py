# short
"""Two vehicles, each with a server and an application in its own namespace. A goal for one never moves the other one"""
from common import *
from px4_ros2_sdk import Vehicle

B = "/opt/px4/build/px4_sitl_sih"; NS = "uav_1"; os.makedirs("/tmp/px4_1", exist_ok=True)
second = subprocess.Popen([f"{B}/bin/px4", "-i", "1", f"{B}/etc", "-s", "etc/init.d-posix/rcS", "-d"], cwd="/tmp/px4_1", stdout=open(f"{LOG}/px4_1.log", "w"), stderr=subprocess.STDOUT)
rclpy.init(); px, server = Px4(), Server(); exe = sh("ros2 pkg prefix px4_ros2_sdk") + "/lib/px4_ros2_sdk/server"
time.sleep(10); print(sh("ros2 topic list | grep vehicle_status")); server1 = subprocess.Popen([exe, "--ros-args", "-r", f"__ns:=/{NS}"], stdout=open(f"{LOG}/server_1.log", "w"), stderr=subprocess.STDOUT)
a = Vehicle(rclpy.create_node("app")); b = Vehicle(rclpy.create_node("app", namespace=NS)); p1 = []
q = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT); m = VehicleLocalPosition; px.node.create_subscription(m, f"/{NS}/fmu/out/vehicle_local_position" + (f"_v{m.MESSAGE_VERSION}" if getattr(m, "MESSAGE_VERSION", 0) else ""), lambda x: p1.append(-x.z), q)
time.sleep(20); print(open(f"{LOG}/server_1.log").read()); print(sh("ros2 action list")); check("both servers run", server.alive() and server1.poll() is None); check("the second vehicle has a position", len(p1) > 0)
r = report("vehicle 1, before its mode is selected", b.takeoff(5)); check("refused", ended(r, NOT_ACTIVE))
pilot("mode ext1"); time.sleep(1); check("takeoff", report("vehicle 0, takeoff", a.takeoff(3)).success); check("vehicle 1 stays on the ground", abs(p1[-1]) < 0.5, f"{p1[-1]:.2f} m"); z = px.pos
print(sh("px4-commander --instance 1 mode ext1")); time.sleep(1); check("takeoff", report("vehicle 1, takeoff", b.takeoff(6)).success); time.sleep(3); check("vehicle 1 is at 6 m", abs(p1[-1] - 6) < 0.7, f"{p1[-1]:.2f} m"); check("vehicle 0 has not moved", max(abs(x - y) for x, y in zip(z, px.pos)) < 1, f"{z} -> {px.pos}")
check("land", report("vehicle 1, land", b.land()).success); check("vehicle 0 still flies", px.armed and px.pos[2] > 2, str(px.pos)); check("land", report("vehicle 0, land", a.land()).success)
server1.kill(); second.kill(); finish()
