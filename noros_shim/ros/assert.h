// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <cassert>
#define ROS_ASSERT(cond) assert(cond)
#define ROS_ASSERT_MSG(cond, ...) assert(cond)
#define ROS_BREAK() assert(false)
