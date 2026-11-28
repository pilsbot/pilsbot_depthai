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

#include "pilsbot_oakd/device_clock.hpp"

namespace pilsbot_oakd
{

namespace
{

int64_t steady_ns(DeviceClock::SteadyTime t)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
}

int64_t offset(const rclcpp::Time & ros_now, DeviceClock::SteadyTime steady_now)
{
  return ros_now.nanoseconds() - steady_ns(steady_now);
}

}  // namespace

DeviceClock::DeviceClock(
  const rclcpp::Time & ros_now, SteadyTime steady_now, std::chrono::nanoseconds tolerance)
: offset_ns_(offset(ros_now, steady_now)), tolerance_ns_(tolerance.count())
{
}

bool DeviceClock::sync(const rclcpp::Time & ros_now, SteadyTime steady_now)
{
  const int64_t measured = offset(ros_now, steady_now);
  const int64_t current = offset_ns_.load();
  const int64_t moved = measured - current;
  if (moved <= tolerance_ns_ && moved >= -tolerance_ns_) {
    return false;
  }
  offset_ns_.store(measured);
  return true;
}

builtin_interfaces::msg::Time DeviceClock::stamp(SteadyTime capture) const
{
  int64_t t = steady_ns(capture) + offset_ns_.load();
  if (t < 0) {
    t = 0;
  }
  builtin_interfaces::msg::Time out;
  out.sec = static_cast<int32_t>(t / 1000000000LL);
  out.nanosec = static_cast<uint32_t>(t % 1000000000LL);
  return out;
}

}  // namespace pilsbot_oakd
