/****************************************************************************
 * Copyright (c) 2026 PX4 Development Team.
 * SPDX-License-Identifier: BSD-3-Clause
 ****************************************************************************/

#pragma once
#include <rcutils/time.h>

#include <rclcpp/rclcpp.hpp>

/**
 * Change the system time by some seconds, but only for the clock of this node
 */
template <int kSeconds>
void changeSystemTime(rclcpp::Node& node)
{
  node.get_clock()->get_clock_handle()->get_now = [](void* /*data*/, rcl_time_point_value_t* now) {
    const rcl_ret_t ret = rcutils_system_time_now(now);
    *now += RCUTILS_S_TO_NS(kSeconds);
    return ret;
  };
}
