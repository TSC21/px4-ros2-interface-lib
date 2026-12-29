"""control.py CHANGE   Builds the server (or the library) without one of its special cases and flies the flight that belongs to it. That flight has to fail, at the check that is meant to find it. If it passes, either it does not see the case, or the lines are not needed"""
import os, re, shutil, subprocess, sys

SERVER, LIB = "px4_ros2_sdk/src/server.hpp", "px4_ros2_cpp/src/components/mode_executor.cpp"
CHANGES = {  # name: flight, the check that has to fail, file, [text, in its place]
    "own_mode_after_late_takeoff": ("late_takeoff", "nothing flies when the pilot arms by hand", SERVER, [("      if (status.nav_state != _mode.id()) {\n        scheduleMode(_mode.id(), [](px4_ros2::Result) {}, true);\n      }\n", "")]),
    "old_goals_after_standing_still": ("frozen_server", "the application has ended: nothing flies", SERVER, [("return now - _last_update_time > kMaxUpdateGap || now - _last_stop_time < 1s;", "return now < _last_stop_time;")]),
    "wait_before_the_motors": ("first_moment", "the motors have not started", SERVER, [("if (_node.now() - _start_time_of_goal > 200ms) {", "if (true) {")]),
    "disarm_that_the_server_did_not_cause": ("pilot_lands", "after a landing with Land the application cannot arm", SERVER, [("    if (was_armed && !is_own_landing) {", "    if (false && was_armed && !is_own_landing) {")]),
    "failsafe_that_clears_on_the_ground": ("failsafe_landing", "refused while it stands there armed", SERVER, [("      _needs_pilot = true;\n      end(Reason::FAILSAFE", "      end(Reason::FAILSAFE")]),
    "disarm_that_ros_did_not_see": ("quick_disarm", "a program cannot arm again after a quick disarm", SERVER, [("      _needs_pilot = true;\n      end(Reason::DISARMED", "      end(Reason::DISARMED")]),
    "arming_by_hand": ("give_back", "armed by hand: the application may fly again", SERVER, [("if (!was_armed || (is_flying && !status.failsafe)) {", "if (is_flying && !status.failsafe) {")]),
    "own_disarm": ("cancel_on_ground", "takeoff still works", SERVER, [("    _is_own_landing = true;\n    return true;", "    return true;")]),
    "own_landing": ("again", "takeoff right after", SERVER, [("    _landed_time = _node.now();\n    _is_own_landing = true;", "    _landed_time = _node.now();")]),
    "own_landing_after_a_low_cancel": ("ramp", "armed", SERVER, [("_is_own_landing |= is_low && result == px4_ros2::Result::Success;", "(void)result, (void)is_low;")]),
    "activation_by_px4": ("late_return", "a program cannot arm after the pilot's landing", SERVER, [("    if (std::exchange(_can_pilot_select, false)) {", "    if (true) {")]),
    "one_arming_at_a_time": ("quick_disarm", "server alive", SERVER, [("    if (_is_arming) {  // arm() must", "    if (false) {  // arm() must")]),
    "cancel_waits_for_the_arming": ("cancel_arming", "motors off after the cancel", SERVER, [("if (_is_arming || (is_low && disarmBeforeTakeoff())) {", "if (is_low && disarmBeforeTakeoff()) {")]),
    "no_takeoff_after_a_cancel": ("cancel_arming", "no takeoff command after the cancel", SERVER, [("} else if (!_goal->is_canceling()) {", "} else {")]),
    "result_of_an_old_goal": ("old_result", "success only at the height", SERVER, [("      if (goal != _goal) {", "      if (false && goal != _goal) {")]),
    "limit_of_100_km": ("refusals", "a go_to to 1e30 m is refused", SERVER, [("if (from_home_ned_m.norm() > 100e3f) {", "if (false) {")]),
    "height_above_zero": ("ground", "a height of 0 and below is refused", SERVER, [("if (request.up <= 0.f) {", "if (false) {")]),
    "keep_the_heading": ("first", "a go_to without a heading keeps it", SERVER, [("request.set_heading ? heading_rad : _mode.localPosition().heading()", "heading_rad")]),
    "no_disarm_after_a_takeoff": ("first", "no disarm was sent in flight", SERVER, [("isArmed() && _vehicle_status->lastValid(1s) && _vehicle_status->last().takeoff_time == 0;", "isArmed() && _vehicle_status->lastValid(1s);")]),
    "end_without_the_automatic_disarm": ("no_auto_disarm", "land ends about 10 s after the landing", SERVER, [("(!isArmed() || _node.now() - *_landed_time > 10s)", "!isArmed()")]),
    "wrapped_heading": ("refusals", "a go_to with a very large heading ends", SERVER, [("std::remainder(request.heading, 2. * M_PI)", "request.heading")]),
    "px4_selects_the_mode_itself": ("late_return", "a program cannot arm after the pilot's landing", SERVER, [("} else if (status.timestamp - _other_mode_start_us > 400'000) {", "} else {")]),
    "refusal_waits_for_the_reason": ("leave_moment", "the reason is the pilot", SERVER, [("if (_node.now() - *_refused_time > 400ms) {", "if (true) {")]),
    "disarm_after_a_cancel": ("cancel_on_ground", "motors off within 2 s", SERVER, [("if (_is_arming || (is_low && disarmBeforeTakeoff())) {", "if (_is_arming) {")]),
    "disarm_after_the_goal_ended": ("cancel_arming", "motors off after the land", SERVER, [("          disarmBeforeTakeoff();  // The goal ended in the meantime\n", "")]),
    "disarm_before_land_and_rtl": ("ramp", "on the ground it ends at once", SERVER, [("    if (disarmBeforeTakeoff()) {\n      on_completed", "    if (false) {\n      on_completed")]),
    "land_after_a_low_cancel": ("ramp", "not stuck just above the ground", SERVER, [("const bool is_low = isOnGround() || _ground_down_m - _mode.position().z() < 1.f;", "const bool is_low = isOnGround();")]),
    "end_after_the_disarm": ("again", "takeoff right after", SERVER, [("_landed_time && (!isArmed() || _node.now() - *_landed_time > 10s)", "_landed_time")]),
    "rest_of_the_takeoff": ("first", "the height is reached when the call ends", SERVER, [("[this, target_ned_m] { flyTo(target_ned_m, _mode.localPosition().heading()); });", "[this] { end(Reason::SUCCESS, \"Success\"); });")]),
    "follow_while_stopping": ("goals", "does not fly back", SERVER, [("_is_stopping = !isSlow();", "_is_stopping = false;")]),
    "global_position_for_takeoff": ("no_global", "takeoff refused before arming", SERVER, [("if (!target_ned_m.allFinite() || !_mode.localPosition().last().xy_global ||\n        !_mode.localPosition().last().z_global) {", "if (!target_ned_m.allFinite()) {")]),
    "other_servers": ("two_servers", "the call tells the truth after somebody has started a second server", SERVER, [('      throw px4_ros2::Exception("Another server is already running");\n', "      _last_time_alone = now;\n")]),
    "longer_than_px4_takes": ("still", "a goal is not refused because the server waited for PX4", SERVER, [("std::chrono::seconds kMaxUpdateGap = 3s;", "std::chrono::milliseconds kMaxUpdateGap = 700ms;")]),
    "orderly_end": ("two_servers", "the second server says why and ends in an orderly way", "px4_ros2_sdk/src/main.cpp", [("catch (const px4_ros2::Exception& exception)", "catch (const std::bad_alloc& exception)")]),
    "library_scheduled_mode_ends_on_a_disarm": ("armed_again", "the mode runs after the vehicle was armed again", LIB, [("  const bool changed_to_disarmed = was_armed && !_is_armed;\n", ""), ("  // On a disarm the fmu leaves the scheduled mode without reporting it as completed\n  if (changed_to_disarmed && _current_scheduled_mode.modeId() != _owned_mode.id()) {\n    _current_scheduled_mode.cancel();\n  }\n\n", "")]),
    "library_arm_ends_after_a_quick_disarm": ("quick_disarm", "the takeoff has ended", LIB, [("  const auto deadline = std::chrono::steady_clock::now() + 1s;\n", ""), ("[this, deadline](", "[this]("), ("return _is_armed || std::chrono::steady_clock::now() > deadline;", "return _is_armed;")]),
}
ELSEWHERE = {  # For a branch with a repair that is not in this one
    "steady_clock": ("clock", "the setpoints go on", "px4_ros2_cpp/include/px4_ros2/utils/clock.hpp", [("""  return node.get_parameter("use_sim_time").as_bool()
             ? node.get_clock()
             : std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);""", "  return node.get_clock();")]),
}

if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__)); repo = os.environ.get("REPO", f"{here}/../.."); work = "/opt/control"; name = sys.argv[1]; flight, check, file, edits = {**CHANGES, **ELSEWHERE}[name]
    for p in dict.fromkeys(("px4_ros2_sdk", file.split("/")[0])): shutil.copytree(f"{repo}/{p}", f"{work}/src/{p}", dirs_exist_ok=True)
    s = open(f"{work}/src/{file}").read()
    for a, b in edits: assert s.count(a) == 1, (name, s.count(a), a); s = s.replace(a, b)
    open(f"{work}/src/{file}", "w").write(s); subprocess.run(["diff", f"{repo}/{file}", f"{work}/src/{file}"])
    if "--dry" in sys.argv: sys.exit()
    subprocess.run(["bash", "-c", f". /opt/ros/jazzy/setup.bash && . /opt/ws/install/setup.bash && cd {work} && colcon build --cmake-args -DBUILD_TESTING=OFF -DCMAKE_CXX_COMPILER_LAUNCHER=ccache"], check=True)
    rc = subprocess.run([f"{here}/fly.sh", flight], env={**os.environ, "OVERLAY": f"{work}/install"}).returncode
    log = open(os.environ.get("LOGS", "/tmp/logs") + "/flight.log").read(); failed = re.findall(r"FAILED (.*)", log); found = [f for f in failed if f.startswith(check) or check in f]
    print(f"\nwithout {name}: {flight} exit {rc}, {len(found)} of its {len(failed)} failures are '{check}'"); sys.exit(0 if rc == 1 and found else 1)
