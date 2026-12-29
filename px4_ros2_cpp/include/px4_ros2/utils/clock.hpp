/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace px4_ros2 {

/**
 * @brief Clock for timers: the clock of the node with use_sim_time, otherwise a steady clock.
 *
 * Without use_sim_time the clock of the node is the system time. When that is set back, a timer on
 * it waits until the old time is reached again.
 * @ingroup utils
 */
static inline rclcpp::Clock::SharedPtr simOrSteadyClock(rclcpp::Node& node)
{
  return node.get_parameter("use_sim_time").as_bool()
             ? node.get_clock()
             : std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
}

}  // namespace px4_ros2
