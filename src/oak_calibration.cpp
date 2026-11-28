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

#include "pilsbot_oakd/oak_calibration.hpp"

#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "pilsbot_oakd/camera_info.hpp"

namespace pilsbot_oakd
{

namespace
{

using dai::CameraBoardSocket;

// The sockets mjpeg_node's pipeline uses.
constexpr CameraBoardSocket kColor = CameraBoardSocket::CAM_A;
constexpr CameraBoardSocket kLeft = CameraBoardSocket::CAM_B;
constexpr CameraBoardSocket kRight = CameraBoardSocket::CAM_C;

const char * socket_name(CameraBoardSocket socket)
{
  switch (socket) {
    case CameraBoardSocket::CAM_A: return "CAM_A";
    case CameraBoardSocket::CAM_B: return "CAM_B";
    case CameraBoardSocket::CAM_C: return "CAM_C";
    default: return "camera";
  }
}

Intrinsics intrinsics(
  const dai::CalibrationHandler & calib, CameraBoardSocket socket, uint32_t width,
  uint32_t height)
{
  // depthai scales the calibrated intrinsics to the requested size and, if
  // the aspect ratio differs, crops the centre like the sensor modes do.
  const auto k = calib.getCameraIntrinsics(
    socket, static_cast<int>(width), static_cast<int>(height));
  Intrinsics out;
  out.width = width;
  out.height = height;
  for (size_t row = 0; row < 3; ++row) {
    for (size_t col = 0; col < 3; ++col) {
      out.k[row * 3 + col] = k.at(row).at(col);
    }
  }
  return out;
}

sensor_msgs::msg::CameraInfo raw_info(
  const dai::CalibrationHandler & calib, CameraBoardSocket socket, uint32_t width,
  uint32_t height, std::vector<std::string> & warnings)
{
  DistortionModel model = DistortionModel::kRationalPolynomial;
  switch (calib.getDistortionModel(socket)) {
    case dai::CameraModel::Perspective:
      break;
    case dai::CameraModel::Fisheye:
      model = DistortionModel::kEquidistant;
      break;
    default:
      throw std::runtime_error(
              std::string(socket_name(socket)) +
              ": camera model not expressible as sensor_msgs/CameraInfo");
  }

  // raw_camera_info() keeps this many; warn about the rest.
  const size_t kept = distortion_coefficient_count(model);
  const auto d_float = calib.getDistortionCoefficients(socket);
  const std::vector<double> d(d_float.begin(), d_float.end());
  for (size_t i = kept; i < d.size(); ++i) {
    if (d[i] != 0.0) {
      warnings.push_back(
        std::string(socket_name(socket)) + ": distortion coefficient " + std::to_string(i) +
        " is " + std::to_string(d[i]) + " but CameraInfo cannot carry it; dropped");
    }
  }
  return raw_camera_info(intrinsics(calib, socket, width, height), model, d);
}

}  // namespace

OakCameraInfo oak_camera_info(const dai::CalibrationHandler & calib, const OakStreamSizes & sizes)
{
  OakCameraInfo out;

  out.color = raw_info(calib, kColor, sizes.color_width, sizes.color_height, out.warnings);

  // Calibrated CAM_B -> CAM_C transform, translation in cm. The right camera
  // sits at +x of the left one, so a point at the left camera's origin has
  // x < 0 in the right camera's frame.
  const auto extrinsics = calib.getCameraExtrinsics(kLeft, kRight);
  const double tx = extrinsics.at(0).at(3);
  const double ty = extrinsics.at(1).at(3);
  const double tz = extrinsics.at(2).at(3);
  const double baseline_m = std::sqrt(tx * tx + ty * ty + tz * tz) / 100.0;
  if (!(tx < 0.0)) {
    out.warnings.push_back(
      "CAM_B -> CAM_C translation x is " + std::to_string(tx) +
      " cm; expected negative (right camera to the right of the left one). "
      "Check the stereo calibration.");
  }

  // The OAK rectifies both mono images onto the right camera's intrinsics.
  const auto stereo = rectified_stereo_camera_info(
    intrinsics(calib, kRight, sizes.mono_width, sizes.mono_height), baseline_m);
  out.left = stereo.left;
  out.right = stereo.right;
  out.depth = stereo.left;
  return out;
}

}  // namespace pilsbot_oakd
