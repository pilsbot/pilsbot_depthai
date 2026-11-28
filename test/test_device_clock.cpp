// Copyright 2026 Johannes Hackbarth
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>

#include "pilsbot_oakd/device_clock.hpp"

namespace
{

using std::chrono::milliseconds;
using std::chrono::microseconds;
using std::chrono::seconds;
using SteadyTime = pilsbot_oakd::DeviceClock::SteadyTime;

// Host steady clock 5000 s after boot, ROS clock at 1.7e9 s (2023).
const SteadyTime kSteady0{seconds(5000)};
const int64_t kRos0Ns = 1700000000LL * 1000000000LL;

rclcpp::Time ros_time(int64_t ns)
{
  return rclcpp::Time(ns, RCL_ROS_TIME);
}

int64_t ns(const builtin_interfaces::msg::Time & t)
{
  return static_cast<int64_t>(t.sec) * 1000000000LL + t.nanosec;
}

TEST(DeviceClock, stamp_is_the_capture_time_on_the_ros_clock)
{
  const pilsbot_oakd::DeviceClock clock(ros_time(kRos0Ns), kSteady0);

  // Captured 40 ms before the clocks were read: 40 ms before ROS "now".
  EXPECT_EQ(ns(clock.stamp(kSteady0 - milliseconds(40))), kRos0Ns - 40000000LL);
  EXPECT_EQ(ns(clock.stamp(kSteady0 + milliseconds(1500))), kRos0Ns + 1500000000LL);
}

TEST(DeviceClock, frames_captured_together_get_the_same_stamp_despite_read_jitter)
{
  // The left and right rectified frames carry the same capture time but are
  // converted on different callback threads, with syncs in between whose two
  // clock readings are a few microseconds apart.
  pilsbot_oakd::DeviceClock clock(ros_time(kRos0Ns), kSteady0, milliseconds(1));
  const auto capture = kSteady0 + milliseconds(10);

  const auto left = clock.stamp(capture);
  EXPECT_FALSE(clock.sync(ros_time(kRos0Ns + 20000000LL + 300000LL), kSteady0 + milliseconds(20)));
  const auto right = clock.stamp(capture);

  EXPECT_EQ(left, right);
  EXPECT_EQ(ns(left), kRos0Ns + 10000000LL);
}

TEST(DeviceClock, follows_a_step_of_the_ros_clock)
{
  // NTP sets the clock of a Jetson without RTC forward by an hour after the
  // node has started.
  pilsbot_oakd::DeviceClock clock(ros_time(kRos0Ns), kSteady0, milliseconds(1));
  const int64_t hour_ns = 3600LL * 1000000000LL;

  EXPECT_TRUE(clock.sync(ros_time(kRos0Ns + hour_ns + 1000000000LL), kSteady0 + seconds(1)));

  EXPECT_EQ(ns(clock.stamp(kSteady0 + seconds(2))), kRos0Ns + hour_ns + 2000000000LL);
}

TEST(DeviceClock, follows_drift_once_it_exceeds_the_tolerance)
{
  pilsbot_oakd::DeviceClock clock(ros_time(kRos0Ns), kSteady0, milliseconds(1));

  // 0.9 ms of drift: kept.
  EXPECT_FALSE(clock.sync(ros_time(kRos0Ns + 900000LL), kSteady0));
  EXPECT_EQ(ns(clock.stamp(kSteady0)), kRos0Ns);
  // 1.2 ms: moved to the new offset.
  EXPECT_TRUE(clock.sync(ros_time(kRos0Ns + 1200000LL), kSteady0));
  EXPECT_EQ(ns(clock.stamp(kSteady0)), kRos0Ns + 1200000LL);
}

TEST(DeviceClock, sub_second_part_is_normalised)
{
  const pilsbot_oakd::DeviceClock clock(ros_time(kRos0Ns + 999999000LL), kSteady0);

  const auto t = clock.stamp(kSteady0 + microseconds(2));

  EXPECT_EQ(t.sec, 1700000001);
  EXPECT_EQ(t.nanosec, 1000u);
}

TEST(DeviceClock, stamp_before_ros_time_zero_is_clamped)
{
  // use_sim_time before the first /clock: ROS "now" is 0.
  const pilsbot_oakd::DeviceClock clock(ros_time(0), kSteady0);

  const auto t = clock.stamp(kSteady0 - milliseconds(40));

  EXPECT_EQ(t.sec, 0);
  EXPECT_EQ(t.nanosec, 0u);
}

}  // namespace
