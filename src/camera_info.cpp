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

#include "pilsbot_oakd/camera_info.hpp"

#include <stdexcept>
#include <string>
#include <vector>

namespace pilsbot_oakd
{

namespace
{

constexpr std::array<double, 9> kIdentity{1, 0, 0, 0, 1, 0, 0, 0, 1};

sensor_msgs::msg::CameraInfo pinhole(const Intrinsics & intrinsics)
{
  sensor_msgs::msg::CameraInfo info;
  info.width = intrinsics.width;
  info.height = intrinsics.height;
  info.k = intrinsics.k;
  info.r = kIdentity;
  // P = [K | 0]
  for (size_t row = 0; row < 3; ++row) {
    for (size_t col = 0; col < 3; ++col) {
      info.p[row * 4 + col] = intrinsics.k[row * 3 + col];
    }
    info.p[row * 4 + 3] = 0.0;
  }
  return info;
}

}  // namespace

size_t distortion_coefficient_count(DistortionModel model)
{
  switch (model) {
    case DistortionModel::kEquidistant:
      return 4;
    case DistortionModel::kRationalPolynomial:
    default:
      return 8;
  }
}

sensor_msgs::msg::CameraInfo raw_camera_info(
  const Intrinsics & intrinsics, DistortionModel model, const std::vector<double> & coefficients)
{
  const size_t count = distortion_coefficient_count(model);
  const std::string name =
    model == DistortionModel::kEquidistant ? "equidistant" : "rational_polynomial";
  if (coefficients.size() < count) {
    throw std::invalid_argument(
            name + " needs " + std::to_string(count) + " distortion coefficients, got " +
            std::to_string(coefficients.size()));
  }

  auto info = pinhole(intrinsics);
  info.distortion_model = name;
  info.d.assign(coefficients.begin(), coefficients.begin() + count);
  return info;
}

RectifiedStereoInfo rectified_stereo_camera_info(const Intrinsics & rectified, double baseline_m)
{
  if (!(baseline_m > 0.0)) {
    throw std::invalid_argument(
            "stereo baseline must be positive, got " + std::to_string(baseline_m) + " m");
  }

  RectifiedStereoInfo stereo;
  stereo.left = pinhole(rectified);
  stereo.left.distortion_model = "plumb_bob";
  stereo.left.d.assign(5, 0.0);

  stereo.right = stereo.left;
  // Tx = -fx * baseline: the right camera's optical centre seen from the left.
  stereo.right.p[3] = -rectified.k[0] * baseline_m;
  return stereo;
}

sensor_msgs::msg::CameraInfo stamped(
  sensor_msgs::msg::CameraInfo info, const std_msgs::msg::Header & header)
{
  info.header = header;
  return info;
}

}  // namespace pilsbot_oakd
