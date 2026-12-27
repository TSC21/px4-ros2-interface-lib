# Quality declaration

[REP 2004](https://www.ros.org/reps/rep-2004.html) lists what a ROS package can promise.
This is where `px4_ros2_cpp` and its Python bindings `px4_ros2_py` stand.
They do not claim a quality level.

| Topic | Today |
| --- | --- |
| Version | The first two numbers are the PX4 version, the last one counts the releases for it. |
| API and ABI | Both can change at any time. There is no promise to keep them stable. |
| Changes | They go through pull requests. CI builds them and runs the unit tests. |
| Documentation | [User guide](https://docs.px4.io/main/en/ros2/px4_ros2_interface_lib.html), [C++ API](https://auterion.github.io/px4-ros2-interface-lib/topics.html), [Python API](https://auterion.github.io/px4-ros2-interface-lib/python/px4_ros2_py.html) |
| License | BSD-3-Clause. The copyright holder is the PX4 Development Team. The package contains [nlohmann/json](https://github.com/nlohmann/json), which has the MIT license. |
| Tests | Unit tests for C++. The [integration tests](https://docs.px4.io/main/en/test_and_ci/integration_testing_px4_ros2_interface) run in the CI of PX4. There are no tests for the Python bindings, and the coverage is not measured. |
| Static analysis | clang-tidy, clang-format and ruff. |
| Dependencies | `px4_msgs`, `rclcpp`, `ament_index_cpp` and Eigen. The Python bindings also need `rclpy`. |
| Platforms | Ubuntu, with Humble, Jazzy, Lyrical and Rolling. |
| Security | See the [Security tab](https://github.com/Auterion/px4-ros2-interface-lib/security). |
