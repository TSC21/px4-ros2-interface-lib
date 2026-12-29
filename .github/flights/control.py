"""control.py CHANGE   Builds the server (or the library) without one of its special cases and flies the flight that belongs to it. That flight has to fail, at the check that is meant to find it. If it passes, either it does not see the case, or the lines are not needed"""
import os, re, shutil, subprocess, sys

SERVER, LIB = "px4_ros2_sdk/src/server.hpp", "px4_ros2_cpp/src/components/mode_executor.cpp"
CHANGES = {  # name: flight, the check that has to fail, file, [text, in its place]
    "own_mode_after_late_takeoff": ("late_takeoff", "nothing flies when the pilot arms by hand", SERVER, [("      if (status.nav_state != _mode.id()) {\n        scheduleMode(_mode.id(), [](px4_ros2::Result) {}, true);\n      }\n", "")]),
    "old_goals_after_standing_still": ("frozen_server", "the application has ended: nothing flies", SERVER, [("return now - _last_update_time > kMaxUpdateGap || now - _last_stop_time < 1s;", "return now < _last_stop_time;")]),
    "wait_before_the_motors": ("first_moment", "the motors have not started", SERVER, [("if (_node.now() - _start_time_of_goal > 200ms) {", "if (true) {")]),
    "pilot_has_taken_over": ("pilot_lands", "after a landing with Land the application cannot arm", SERVER, [("_pilot_has_taken_over = true;  // Also if it was during a failsafe", "_pilot_has_taken_over = false;"), ("      _pilot_has_taken_over = true;\n      end(Reason::PILOT", "      end(Reason::PILOT")]),
    "px4_selects_the_mode_itself": ("give_back", "after Land", SERVER, [("} else if (status.timestamp - _other_mode_start_us > 400'000) {", "} else {")]),
    "last_target_after_a_landing": ("late_takeoff", "nothing flies to the last target", SERVER, [("      // takeoff command that comes just after a disarm, and stays in the Takeoff mode.\n      _mode.stop();\n", "")]),
    "refusal_waits_for_the_reason": ("leave_moment", "the reason is the pilot", SERVER, [("if (_node.now() - *_refused_time > 400ms) {", "if (true) {")]),
    "disarm_after_a_cancel": ("cancel_on_ground", "motors off within 2 s", SERVER, [("if (_is_arming || (is_low && disarmBeforeTakeoff())) {", "if (_is_arming) {")]),
    "disarm_after_the_goal_ended": ("cancel_on_ground", "motors off within 2 s", SERVER, [("          disarmBeforeTakeoff();  // The goal ended in the meantime\n", "")]),
    "disarm_before_land_and_rtl": ("ramp", "not stuck just above the ground", SERVER, [("    if (disarmBeforeTakeoff()) {\n      on_completed", "    if (false) {\n      on_completed")]),
    "land_after_a_low_cancel": ("ramp", "not stuck just above the ground", SERVER, [("const bool is_low = isOnGround() || _ground_down_m - _mode.position().z() < 1.f;", "const bool is_low = isOnGround();")]),
    "end_after_the_disarm": ("again", "takeoff right after", SERVER, [("_landed_time && (!isArmed() || _node.now() - *_landed_time > 10s)", "_landed_time")]),
    "rest_of_the_takeoff": ("first", "the height is reached when the call ends", SERVER, [("[this, target_ned_m] { flyTo(target_ned_m, _mode.localPosition().heading()); });", "[this] { end(Reason::SUCCESS, \"Success\"); });")]),
    "follow_while_stopping": ("goals", "does not fly back", SERVER, [("_is_stopping = !isSlow();", "_is_stopping = false;")]),
    "global_position_for_takeoff": ("no_global", "takeoff refused before arming", SERVER, [("if (!target_ned_m.allFinite() || !_mode.localPosition().last().xy_global ||\n        !_mode.localPosition().last().z_global) {", "if (!target_ned_m.allFinite()) {")]),
    "other_servers": ("two_servers", "the application never hears that the mode is not active", SERVER, [('      throw px4_ros2::Exception("Another server is already running");\n', "      _last_time_alone = now;\n")]),
    "longer_than_px4_takes": ("still", "a goal is not refused because the server waited for PX4", SERVER, [("kMaxUpdateGap = 3s;", "kMaxUpdateGap = 700ms;")]),
    "library_scheduled_mode_ends_on_a_disarm": ("armed_again", "the mode runs after the vehicle was armed again", LIB, [("  const bool changed_to_disarmed = was_armed && !_is_armed;\n", ""), ("  // On a disarm the fmu leaves the scheduled mode without reporting it as completed\n  if (changed_to_disarmed && _current_scheduled_mode.modeId() != _owned_mode.id()) {\n    _current_scheduled_mode.cancel();\n  }\n\n", "")]),
    "library_arm_ends_after_a_quick_disarm": ("quick_disarm", "the takeoff has ended", LIB, [("  const auto deadline = std::chrono::steady_clock::now() + 1s;\n", ""), ("[this, deadline](", "[this]("), ("return _is_armed || std::chrono::steady_clock::now() > deadline;", "return _is_armed;")]),
}
if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__)); repo = os.environ.get("REPO", f"{here}/../.."); work = "/opt/control"; name = sys.argv[1]; flight, check, file, edits = CHANGES[name]
    for p in dict.fromkeys(("px4_ros2_sdk", file.split("/")[0])): shutil.copytree(f"{repo}/{p}", f"{work}/src/{p}", dirs_exist_ok=True)
    s = open(f"{work}/src/{file}").read()
    for a, b in edits: assert s.count(a) == 1, (name, s.count(a), a); s = s.replace(a, b)
    open(f"{work}/src/{file}", "w").write(s); subprocess.run(["diff", f"{repo}/{file}", f"{work}/src/{file}"])
    if "--dry" in sys.argv: sys.exit()
    subprocess.run(["bash", "-c", f". /opt/ros/jazzy/setup.bash && . /opt/ws/install/setup.bash && cd {work} && colcon build --allow-overriding px4_ros2_cpp px4_ros2_sdk --cmake-args -DBUILD_TESTING=OFF -DCMAKE_CXX_COMPILER_LAUNCHER=ccache"], check=True)
    rc = subprocess.run([f"{here}/fly.sh", flight], env={**os.environ, "OVERLAY": f"{work}/install"}).returncode
    log = open(os.environ.get("LOGS", "/tmp/logs") + "/flight.log").read(); failed = re.findall(r"FAILED (.*)", log); found = [f for f in failed if f.startswith(check) or check in f]
    print(f"\nwithout {name}: {flight} exit {rc}, {len(found)} of its {len(failed)} failures are '{check}'"); sys.exit(0 if rc == 1 and found else 1)
