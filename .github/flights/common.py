"""Helpers of the flights: the pilot is px4-commander, the application uses the calls of px4_ros2_sdk."""
import atexit, os, signal, subprocess, sys, threading, time
import rclpy
from px4_msgs.msg import ManualControlSetpoint, VehicleLandDetected, VehicleLocalPosition, VehicleStatus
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
def pilot(c): subprocess.run(["px4-commander"] + c.split(), stdout=subprocess.DEVNULL); log(f"PILOT: commander {c}")


def check(name, ok, detail=""):
    log(("ok    " if ok else "FAILED"), name, detail)
    if not ok: failed.append(name)


class Px4:
    """What PX4 reports, with its own node and thread. Every change is written to the log."""

    def __init__(self, wait=True):
        self.node = rclpy.create_node("monitor"); self.s = self.p = self.l = None; self.stick = None; self.key = None; self.t_print = 0.0; self.history = []
        q = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        v = lambda m: f"_v{m.MESSAGE_VERSION}" if getattr(m, "MESSAGE_VERSION", 0) else ""
        self.node.create_subscription(VehicleStatus, "fmu/out/vehicle_status" + v(VehicleStatus), self._status, q)
        self.node.create_subscription(VehicleLocalPosition, "fmu/out/vehicle_local_position" + v(VehicleLocalPosition), self._pos, q)
        self.node.create_subscription(VehicleLandDetected, "fmu/out/vehicle_land_detected" + v(VehicleLandDetected), lambda m: setattr(self, "l", m), q)
        self.ex = SingleThreadedExecutor(); self.ex.add_node(self.node)
        self.stick_pub = self.node.create_publisher(ManualControlSetpoint, "fmu/in/manual_control_input" + v(ManualControlSetpoint), 1); self.node.create_timer(0.05, self._send_stick)
        self.stop = Future(); self.thread = threading.Thread(target=self._spin, daemon=True); self.thread.start(); atexit.register(self._end)
        if wait: self.until("PX4 can arm", lambda: self.s is not None and self.s.pre_flight_checks_pass and self.p is not None, 60)

    def _send_stick(self):
        """The pilot's joystick: throttle -1 to 1, 0 holds the height in Position mode. None: no joystick"""
        if self.stick is None: return
        t = self.node.get_clock().now().nanoseconds // 1000
        self.stick_pub.publish(ManualControlSetpoint(timestamp=t, timestamp_sample=t, valid=True, data_source=ManualControlSetpoint.SOURCE_MAVLINK_0, throttle=float(self.stick)))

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

    def __init__(self, wait=True): self.f = open(f"{LOG}/server.log", "a"); self.start(wait)

    def start(self, wait=True):
        exe = sh("ros2 pkg prefix px4_ros2_sdk") + "/lib/px4_ros2_sdk/server"
        self.f.write("---- start\n"); self.f.flush(); n = os.path.getsize(f"{LOG}/server.log")
        self.p = subprocess.Popen([exe], stdout=self.f, stderr=subprocess.STDOUT); log("SERVER: started")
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
REASONS = {"Success": 1, "Canceled": 2, "Replaced by a new goal": 3, "The pilot switched the mode": 4, "The pilot has taken over. Select another mode and then 'ROS 2 SDK' again": 4, "A failsafe took over": 5, "The vehicle was disarmed": 6, NOT_ACTIVE: 8,
           "PX4 did not answer": 9, "The server did not answer in time": 9, "The server is not running": 9, "The server does not respond": 9, "The connection to the server is lost": 9}


def ended(r, message):
    """The call has ended with this message and with the reason that belongs to it (7, refused, for all others)"""
    return r.message == message and r.reason == REASONS.get(message, 7) and r.success == (message == "Success")


def report(name, task, t0=None):
    r = task.wait(); log(f"  -> {name}: {'success' if r.success else 'failed '} {r.reason} '{r.message}'" + (f" after {time.time() - t0:.2f} s" if t0 else "")); return r


def select_sdk():
    """Selects the mode by its name, as in a ground station. After a restart of the server it can have another number"""
    e = [l.split("External Mode ")[1] for l in sh("px4-commander status").splitlines() if "External Mode " in l and "ROS 2 SDK" in l]; log("      PX4 lists", e); pilot("mode ext" + e[-1][0])


def finish():
    log("RESULT:", "all checks ok" if not failed else f"{len(failed)} FAILED: {failed}")
    sys.stdout.flush(); sys.exit(1 if failed else 0)
