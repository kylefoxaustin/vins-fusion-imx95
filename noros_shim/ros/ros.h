// SPDX-License-Identifier: GPL-3.0-or-later
// [vins-fusion-imx95 no-ROS shim] Minimal stand-in for ros/ros.h so VINS-Fusion's core
// (estimator, factors, initial, feature tracker) builds and runs WITHOUT a ROS install.
// Provides: logging macros (printf/stream), ros::Time, ros::NodeHandle. Output-side ROS
// (publishers/messages) is handled by the stubbed visualization layer, not here.
#pragma once
#include <cstdio>
#include <cstdint>
#include <string>
#include <iostream>
#include <cassert>
#include <chrono>

namespace ros {
struct Time {
    double t_{0.0};
    Time() {}
    Time(double t) : t_(t) {}
    double toSec() const { return t_; }
    Time& fromSec(double t) { t_ = t; return *this; }
    static Time now() {
        using namespace std::chrono;
        return Time(duration<double>(steady_clock::now().time_since_epoch()).count());
    }
};
struct NodeHandle {
    NodeHandle() {}
    NodeHandle(const std::string&) {}
    template <typename T> bool getParam(const std::string&, T&) const { return false; }
    template <typename T> void param(const std::string&, T& v, const T& d) const { v = d; }
    void shutdown() {}
};
inline void init(int, char**, const std::string&) {}
inline bool ok() { return true; }
inline void spin() {}
inline void shutdown() {}
} // namespace ros

// printf-style logging
#define ROS_INFO(...)  do { std::fprintf(stderr, __VA_ARGS__); std::fprintf(stderr, "\n"); } while(0)
#define ROS_WARN(...)  do { std::fprintf(stderr, "[WARN] ");  std::fprintf(stderr, __VA_ARGS__); std::fprintf(stderr, "\n"); } while(0)
#define ROS_ERROR(...) do { std::fprintf(stderr, "[ERROR] "); std::fprintf(stderr, __VA_ARGS__); std::fprintf(stderr, "\n"); } while(0)
#define ROS_DEBUG(...) ((void)0)
// stream-style logging
#define ROS_INFO_STREAM(x)  do { std::cerr << x << std::endl; } while(0)
#define ROS_WARN_STREAM(x)  do { std::cerr << "[WARN] " << x << std::endl; } while(0)
#define ROS_ERROR_STREAM(x) do { std::cerr << "[ERROR] " << x << std::endl; } while(0)
#define ROS_DEBUG_STREAM(x) ((void)0)
#ifndef ROS_BREAK
#define ROS_BREAK() assert(false)
#endif
