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

#ifndef PILSBOT_OAKD__DEVICE_CLOCK_HPP_
#define PILSBOT_OAKD__DEVICE_CLOCK_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>

#include "builtin_interfaces/msg/time.hpp"
#include "rclcpp/time.hpp"

namespace pilsbot_oakd
{

/// Maps the capture time depthai gives each frame (ImgFrame::getTimestamp(),
/// the host's steady clock synchronised with the device) to ROS time.
///
/// The offset between the two clocks is kept fixed and only moved when the
/// ROS clock has run away from it by more than `tolerance` (an NTP step on a
/// Jetson without RTC, or slow drift). So frames captured at the same instant
/// get the same stamp, whichever depthai callback thread converts them and
/// when, and the stamps still follow the ROS clock.
///
/// Thread-safe: stamp() and sync() may be called from different threads.
class DeviceClock
{
public:
  using SteadyTime = std::chrono::steady_clock::time_point;

  /// @param ros_now, steady_now the two clocks read at (nearly) the same moment.
  DeviceClock(
    const rclcpp::Time & ros_now, SteadyTime steady_now,
    std::chrono::nanoseconds tolerance = std::chrono::milliseconds(1));

  /// Re-reads the offset; moves it only if it changed by more than the tolerance.
  /// @return true if the offset was moved.
  bool sync(const rclcpp::Time & ros_now, SteadyTime steady_now);

  /// ROS stamp of a frame captured at `capture` (host steady clock).
  /// Clamped to 0 if it would be negative (e.g. sim time not yet received).
  builtin_interfaces::msg::Time stamp(SteadyTime capture) const;

private:
  std::atomic<int64_t> offset_ns_;
  int64_t tolerance_ns_;
};

}  // namespace pilsbot_oakd

#endif  // PILSBOT_OAKD__DEVICE_CLOCK_HPP_
