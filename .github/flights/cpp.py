# params: RTL_RETURN_ALT=12
"""The C++ calls, in a program of its own that finds the package as the page says: the two lines of the page, go_to_global, cancel, a goal that replaces another one, and waiting in a callback of a node that spins. Also what the page says about go_to and rtl: straight, 5 m/s, first up to the return height, and home is where the vehicle was last armed"""
import math, re, tempfile
from common import *

page = next(p for p in ("../../px4_ros2_sdk/README.md", "/work/finalwt/px4_ros2_sdk/README.md") if os.path.exists(p)); lines = re.findall(r"```cpp\n(.*?)```", open(page).read(), re.S)[0]
CMAKE = """cmake_minimum_required(VERSION 3.16)
project(my_app)
find_package(px4_ros2_sdk REQUIRED)
add_executable(my_app main.cpp)
target_compile_options(my_app PRIVATE -Wall -Wextra -Werror)
target_link_libraries(my_app px4_ros2_sdk::px4_ros2_sdk)
"""
MAIN = """#include <iostream>
#include <px4_ros2_sdk/vehicle.hpp>
static void print(const std::string& name, const px4_ros2_sdk::Result& result) { std::cout << name << ": " << int(result.reason) << " " << result.message << std::endl; }
int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<rclcpp::Node>("my_app");
  if (std::string(argv[1]) == "lines") {
    // The first line of the page, a takeoff, and the second one
    LINE_1
    print("takeoff", vehicle.takeoff(5.f).wait());
    LINE_2
    print("goTo", result);
    const px4_ros2_sdk::Task task = vehicle.goTo(80.f, 0.f, 5.f);
    std::this_thread::sleep_for(std::chrono::seconds(5));
    std::cout << "distance " << task.distanceRemaining() << " done " << task.done() << std::endl;
    task.cancel();
    print("canceled", task.wait());
    const px4_ros2_sdk::Task old = vehicle.goTo(80.f, 0.f, 5.f);
    const px4_ros2_sdk::Task next = vehicle.goToGlobal(std::atof(argv[2]), std::atof(argv[3]), 5.f, 1.57f);
    print("replaced", old.wait());
    print("goToGlobal", next.wait());
    print("rtl", vehicle.rtl().wait());
  } else {
    // In a callback, while the node spins, and with a vehicle that is made in there
    std::unique_ptr<px4_ros2_sdk::Vehicle> vehicle;
    const auto timer = node->create_wall_timer(std::chrono::seconds(1), [&] {
      vehicle = std::make_unique<px4_ros2_sdk::Vehicle>(*node);
      print("takeoff", vehicle->takeoff(3.f).wait());
      print("goTo", vehicle->goTo(0.f, 5.f, 3.f, 0.f).wait());
      print("land", vehicle->land().wait());
      vehicle.reset();
      rclcpp::shutdown();
    });
    rclcpp::spin(node);
  }
  rclcpp::shutdown();
}
"""
folder = tempfile.mkdtemp(); first, second = lines.strip().splitlines(); open(f"{folder}/CMakeLists.txt", "w").write(CMAKE); open(f"{folder}/main.cpp", "w").write(MAIN.replace("LINE_1", first).replace("LINE_2", second))
r = subprocess.run("cmake -B build -S . && cmake --build build", shell=True, cwd=folder, capture_output=True, text=True); check("a program with the lines of the page compiles without a warning", r.returncode == 0, (r.stdout + r.stderr)[-1500:] if r.returncode else f"{first} | {second}")

def run(*arguments):
    r = subprocess.run([f"{folder}/build/my_app", *arguments], capture_output=True, text=True, timeout=400); print(r.stdout + r.stderr, flush=True); check(f"the program {arguments[0]} ends by itself", r.returncode == 0, f"exit code {r.returncode}"); return dict(l.split(": ", 1) for l in r.stdout.splitlines() if ": " in l), r.stdout

rclpy.init(); px, server = Px4(), Server(); pilot("mode ext1"); time.sleep(1); path = []  # position, heading, speed, mode
def follow():
    while True: path.append((px.pos, px.p.heading, px.speed, px.mode)); time.sleep(0.05)
threading.Thread(target=follow, daemon=True).start()
# 20 m east of the place where it stands
lat, lon = px.p.ref_lat, px.p.ref_lon + math.degrees(20 / (6371000.0 * math.cos(math.radians(px.p.ref_lat))))
said, out = run("lines", f"{lat:.8f}", f"{lon:.8f}")
for name, result in (("takeoff", "1 Success"), ("goTo", "1 Success"), ("canceled", "2 Canceled"), ("replaced", "3 Replaced by a new goal"), ("goToGlobal", "1 Success"), ("rtl", "1 Success")): check(f"{name} ends with '{result}'", said.get(name) == result, said.get(name))
distance = float(re.search(r"distance (\S+) done 0", out).group(1)) if re.search(r"distance (\S+) done 0", out) else math.nan
check("the distance goes down", 30 < distance < 65, f"{distance} m of 70 after 5 s"); check("it was 20 m east and looked east there", any(abs(p[1] - 20) < 1 and abs(h - 1.57) < 0.2 for p, h, *_ in path))
fast = max(s for *_, s, m in path if m == "EXTERNAL1"); check("the cruise speed is 5 m/s", 4.6 < fast < 5.4, f"{fast:.2f} m/s at most"); aside = max(abs(p[1]) for p, *_ in path[:next(i for i, x in enumerate(path) if x[0][0] > 20)]); check("it flies straight", aside < 0.6, f"at most {aside} m beside the line on 20 m")
high = max(p[2] for p, *_, m in path if m == "AUTO_RTL"); check("rtl climbs to the return height first", 11 < high < 13.5, f"{high} m"); check("it has landed where it started", px.landed and not px.armed and abs(px.pos[0]) < 1 and abs(px.pos[1]) < 1, str(px.pos))
for east in (5, 10):  # Each time 5 m from home, and home goes along
    time.sleep(1); said, out = run("callback")
    for name in ("takeoff", "goTo", "land"): check(f"in a callback: {name}", said.get(name) == "1 Success", said.get(name))
    check(f"it has landed {east} m east of the first place", px.landed and not px.armed and abs(px.pos[1] - east) < 1 and abs(px.pos[0]) < 1, str(px.pos))
check("server alive", server.alive())
finish()
