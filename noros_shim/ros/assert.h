#pragma once
#include <cassert>
#define ROS_ASSERT(cond) assert(cond)
#define ROS_ASSERT_MSG(cond, ...) assert(cond)
#define ROS_BREAK() assert(false)
