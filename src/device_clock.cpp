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

// Stub: the tests in test/test_device_clock.cpp come first.

DeviceClock::DeviceClock(
  const rclcpp::Time &, SteadyTime, std::chrono::nanoseconds tolerance)
: offset_ns_(0), tolerance_ns_(tolerance.count())
{
}

bool DeviceClock::sync(const rclcpp::Time &, SteadyTime)
{
  return false;
}

builtin_interfaces::msg::Time DeviceClock::stamp(SteadyTime) const
{
  return builtin_interfaces::msg::Time();
}

}  // namespace pilsbot_oakd
