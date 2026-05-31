// SPDX-License-Identifier: GPL-3.0-or-later
// [no-ROS shim] minimal std_msgs::Header
#pragma once
#include <ros/ros.h>
#include <string>
#include <cstdint>
namespace std_msgs {
struct Header {
    uint32_t seq{0};
    ros::Time stamp;
    std::string frame_id;
};
} // namespace std_msgs
