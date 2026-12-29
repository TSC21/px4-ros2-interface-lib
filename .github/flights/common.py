"""Helpers of the flights: the pilot is px4-commander, the application uses the calls of px4_ros2_sdk."""
import atexit, os, queue, re, signal, subprocess, sys, threading, time
import rclpy
from px4_msgs.msg import ArmingCheckReply, ManualControlSetpoint, VehicleCommand, VehicleLandDetected, VehicleLocalPosition, VehicleStatus
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.task import Future

LOG = os.environ.get("LOGDIR", "/tmp")
T0 = time.time()
NAV = {v: k[17:] for k, v in VehicleStatus.__class__._Metaclass_VehicleStatus__constants.items() if k.startswith("NAVIGATION_STATE_")} \
    if hasattr(VehicleStatus.__class__, "_Metaclass_VehicleStatus__constants") else {}
failed = []


def log(*a): print(f"{time.time() - T0:7.2f}", *a, flush=True)
def sh(c): return subprocess.run(c, shell=True, capture_output=True, text=True).stdout.strip()
def px4(c): out = sh(f"px4-{c} 2>&1 | tail -1"); log(f"PX4: {c} -> {out or 'ok'}")
def pilot(c):
    r = subprocess.run(["px4-commander"] + c.split(), capture_output=True, text=True); out = " ".join((r.stdout + r.stderr).split()); log(f"PILOT: commander {c}", out)
    if re.search("unsupported|missing argument|unknown command|not running|usage", out, re.I): check(f"PX4 knows 'commander {c}'", False, out)  # It exits with 0 all the same


def check(name, ok, detail=""):
    log(("ok    " if ok else "FAILED"), name, detail)
    if not ok: failed.append(name)
    return ok


class Px4:
    """What PX4 reports, with its own node and thread. Every change is written to the log."""

    def __init__(self, wait=True):
        self.node = rclpy.create_node("monitor"); self.s = self.p = self.l = None; self.stick = None; self.roll = self.pitch = self.yaw = 0.0; self.key = None; self.t_print = 0.0; self.history = []
        q = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        v = lambda m: f"_v{m.MESSAGE_VERSION}" if getattr(m, "MESSAGE_VERSION", 0) else ""
        self.node.create_subscription(VehicleStatus, "fmu/out/vehicle_status" + v(VehicleStatus), self._status, q)
        self.node.create_subscription(VehicleLocalPosition, "fmu/out/vehicle_local_position" + v(VehicleLocalPosition), self._pos, q)
        self.node.create_subscription(VehicleLandDetected, "fmu/out/vehicle_land_detected" + v(VehicleLandDetected), lambda m: setattr(self, "l", m), q)
        self.ex = SingleThreadedExecutor(); self.ex.add_node(self.node)
        self.stick_pub = self.node.create_publisher(ManualControlSetpoint, "fmu/in/manual_control_input" + v(ManualControlSetpoint), 1); self.node.create_timer(0.02, self._send_stick)
        self.command_pub = self.node.create_publisher(VehicleCommand, "fmu/in/vehicle_command" + v(VehicleCommand), 1)
        self.stop = Future(); self.thread = threading.Thread(target=self._spin, daemon=True); self.thread.start(); atexit.register(self._end)
        if wait: self.until("PX4 can arm", lambda: self.s is not None and self.s.pre_flight_checks_pass and self.p is not None, 60)

    def _send_stick(self):
        """The pilot's joystick: throttle -1 to 1, 0 holds the height in Position mode. None: no joystick"""
        if self.stick is None: return
        t = self.node.get_clock().now().nanoseconds // 1000
        self.stick_pub.publish(ManualControlSetpoint(timestamp=t, timestamp_sample=t, valid=True, data_source=ManualControlSetpoint.SOURCE_MAVLINK_0, throttle=float(self.stick), roll=float(self.roll), pitch=float(self.pitch), yaw=float(self.yaw)))

    def _spin(self):
        try: self.ex.spin_until_future_complete(self.stop)
        except Exception as e: print("monitor ended:", type(e).__name__)

    def _end(self): self.stop.set_result(None); self.thread.join()

    def _status(self, m):
        self.s = m; k = (self.armed, self.mode, m.executor_in_charge, m.failsafe)
        if k != self.key:
            self.key = k; self.history.append((time.time(), *k)); log(f"      px4: armed={k[0]} mode={k[1]} in_charge={k[2]} failsafe={k[3]} at {self.pos}")

    def _pos(self, m): self.p = m

    @property
    def armed(self): return self.s is not None and self.s.arming_state == 2
    @property
    def mode(self): return NAV.get(self.s.nav_state, str(self.s.nav_state)) if self.s else None
    @property
    def pos(self): return (round(self.p.x, 1), round(self.p.y, 1), round(-self.p.z, 1)) if self.p else None
    @property
    def speed(self): return (self.p.vx ** 2 + self.p.vy ** 2 + self.p.vz ** 2) ** 0.5
    @property
    def landed(self): return self.l is not None and self.l.landed

    def until(self, what, f, timeout=60.0, quiet=False):
        t = time.time()
        while time.time() - t < timeout:
            if f(): log(f"      {what} after {time.time() - t:.2f} s"); return True
            time.sleep(0.02)
        if not quiet: check(what, False, f"not within {timeout} s"); 
        return False


class Server:
    """The action server as a process of its own"""

    def __init__(self, wait=True, arguments=()): self.f = open(f"{LOG}/server.log", "a"); self.arguments = list(arguments); self.start(wait)

    def start(self, wait=True):
        exe = sh("ros2 pkg prefix px4_ros2_sdk") + "/lib/px4_ros2_sdk/server"
        self.f.write("---- start\n"); self.f.flush(); n = os.path.getsize(f"{LOG}/server.log")
        self.p = subprocess.Popen([exe, *self.arguments], stdout=self.f, stderr=subprocess.STDOUT); log("SERVER: started")
        t = time.time()
        while wait and time.time() - t < 40:
            if "Ready" in open(f"{LOG}/server.log").read()[n:]: log(f"SERVER: ready after {time.time() - t:.1f} s"); return
            if self.p.poll() is not None: break
            time.sleep(0.1)
        if wait: check("server ready", False, f"exit code {self.p.poll()}")

    def kill(self, s=signal.SIGKILL): self.p.send_signal(s); log(f"SERVER: {signal.Signals(s).name}")
    def alive(self): return self.p.poll() is None
    def log(self): return open(f"{LOG}/server.log").read()


NOT_ACTIVE = "The mode 'ROS 2 SDK' is not active in PX4. If it is listed twice, select another mode first"
PILOT_NEEDED = "The pilot or PX4 has landed or disarmed the vehicle. Select another mode and then 'ROS 2 SDK' again"
REASONS = {"Success": 1, "Canceled": 2, "Replaced by a new goal": 3, "The pilot switched the mode": 4, PILOT_NEEDED: 4, "A failsafe took over": 5, "The vehicle was disarmed": 6, NOT_ACTIVE: 8,
           "PX4 did not answer": 9, "The server did not answer in time": 9, "The server is not running": 9, "The server does not respond": 9, "The connection to the server is lost": 9}


def ended(r, message):
    """The call has ended with this message and with the reason that belongs to it (7, refused, for all others)"""
    return r.message == message and r.reason == REASONS.get(message, 7) and r.success == (message == "Success")


def report(name, task, t0=None):
    r = task.wait(); log(f"  -> {name}: {'success' if r.success else 'failed '} {r.reason} '{r.message}'" + (f" after {time.time() - t0:.2f} s" if t0 else "")); return r


def listen(px, message, topic, callback):
    """Another subscription in the thread of the monitor"""
    v = getattr(message, "MESSAGE_VERSION", 0); px.node.create_subscription(message, topic + (f"_v{v}" if v else ""), callback, QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))


def late_status(px, delay):
    """The server gets each vehicle_status this much later (seconds, or a function of the message). PX4 does the same now and then: after two of them it holds the next one back for up to 0.2 s (rate_limit in dds_topics.yaml). Returns the arguments for the server"""
    v = getattr(VehicleStatus, "MESSAGE_VERSION", 0); topic = "fmu/out/vehicle_status" + (f"_v{v}" if v else ""); waiting = queue.Queue(); q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT); publisher = px.node.create_publisher(VehicleStatus, "late_vehicle_status", q)
    def send():
        while True: due, m = waiting.get(); time.sleep(max(0.0, due - time.time())); publisher.publish(m)
    threading.Thread(target=send, daemon=True).start(); px.node.create_subscription(VehicleStatus, topic, lambda m: waiting.put((time.time() + (delay(m) if callable(delay) else delay), m)), q); return ["--ros-args", "-r", f"{topic}:=late_vehicle_status"]


def within(seconds, task):
    """The result of a call, or None if it still runs after this time. Then it is canceled"""
    t = time.time()
    while not task.done() and time.time() - t < seconds: time.sleep(0.02)
    if task.done(): return task.wait()
    task.cancel(); task.wait(); return None


def pauses(px, message, topic, accept=lambda m: True):
    """Returns a function with the longest time without such a message since its last call"""
    times = [time.time()]; listen(px, message, topic, lambda m: times.append(time.time()) if accept(m) else None)
    def longest(): t = times[:] + [time.time()]; times[:] = times[-1:]; return max(b - a for a, b in zip(t, t[1:]))
    return longest


def answers(px):
    """The pauses between the answers of the server to PX4, which asks every 0.3 s if the mode can run. After four questions without an answer PX4 gives the mode up"""
    return pauses(px, ArmingCheckReply, "fmu/in/arming_check_reply", lambda m: m.registration_id == 0)


def entries():
    """The modes with the name of the SDK, as PX4 lists them: (number, nav_state)"""
    return [tuple(int(x) for x in re.findall(r"External Mode (\d+): nav_state: (\d+), name: ROS 2 SDK", l)[0]) for l in sh("px4-commander status").splitlines() if "name: ROS 2 SDK" in l]


def select_sdk(px):
    """Selects the last entry with this name, as a ground station does. After a restart of the server it can have another number, and the PX4 shell only knows ext1"""
    e = entries(); log("PILOT: selects ROS 2 SDK, PX4 lists", e)
    px.command_pub.publish(VehicleCommand(command=VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=4.0, param3=10.0 + e[-1][0]))  # Main mode Auto, sub mode External 1 is 11


def select_again():
    """The pilot agrees again: selects another mode, and then the one of the SDK. Needed after each landing and disarm that no program has asked for"""
    pilot("mode auto:loiter"); time.sleep(1); pilot("mode ext1"); time.sleep(0.6)


def finish():
    log("RESULT:", "all checks ok" if not failed else f"{len(failed)} FAILED: {failed}")
    sys.stdout.flush(); sys.exit(1 if failed else 0)
