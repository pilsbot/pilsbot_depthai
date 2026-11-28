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

#ifndef PILSBOT_OAKD__CAMERA_INFO_HPP_
#define PILSBOT_OAKD__CAMERA_INFO_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "sensor_msgs/msg/camera_info.hpp"
#include "std_msgs/msg/header.hpp"

// Calibration -> sensor_msgs/CameraInfo, without depthai and without a device.
// The depthai side (reading the OAK's calibration) is in oak_calibration.hpp.

namespace pilsbot_oakd
{

/// Pinhole intrinsics of an image as it is published.
struct Intrinsics
{
  uint32_t width{0};
  uint32_t height{0};
  /// Row-major 3x3 camera matrix [fx 0 cx; 0 fy cy; 0 0 1].
  std::array<double, 9> k{};
};

enum class DistortionModel
{
  /// OpenCV k1,k2,p1,p2,k3,k4,k5,k6 (ROS "rational_polynomial").
  kRationalPolynomial,
  /// OpenCV fisheye k1,k2,k3,k4 (ROS "equidistant").
  kEquidistant,
};

/// Number of distortion coefficients CameraInfo carries for `model`
/// (8 for rational_polynomial, 4 for equidistant).
size_t distortion_coefficient_count(DistortionModel model);

/// CameraInfo of an unrectified image: K, D, identity R, P = [K | 0].
/// Extra coefficients beyond the model's count (depthai gives 14 for the
/// perspective model) are dropped.
/// @throws std::invalid_argument if there are fewer coefficients than the model needs.
sensor_msgs::msg::CameraInfo raw_camera_info(
  const Intrinsics & intrinsics, DistortionModel model, const std::vector<double> & coefficients);

struct RectifiedStereoInfo
{
  sensor_msgs::msg::CameraInfo left;
  sensor_msgs::msg::CameraInfo right;
};

/// CameraInfo of a rectified stereo pair that shares the intrinsics
/// `rectified`, with the left camera as the reference: no distortion,
/// identity R, P = [K | 0] on the left and P[3] = -fx * baseline on the right.
/// @param baseline_m distance between the two optical centres in metres.
/// @throws std::invalid_argument if baseline_m is not positive.
RectifiedStereoInfo rectified_stereo_camera_info(const Intrinsics & rectified, double baseline_m);

/// `info` with the header of the image it belongs to.
sensor_msgs::msg::CameraInfo stamped(
  sensor_msgs::msg::CameraInfo info, const std_msgs::msg::Header & header);

}  // namespace pilsbot_oakd

#endif  // PILSBOT_OAKD__CAMERA_INFO_HPP_
