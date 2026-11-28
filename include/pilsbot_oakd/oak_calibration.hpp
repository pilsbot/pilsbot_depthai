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

#ifndef PILSBOT_OAKD__OAK_CALIBRATION_HPP_
#define PILSBOT_OAKD__OAK_CALIBRATION_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include <depthai/device/CalibrationHandler.hpp>

#include "sensor_msgs/msg/camera_info.hpp"

namespace pilsbot_oakd
{

/// Sizes of the images mjpeg_node publishes.
struct OakStreamSizes
{
  uint32_t color_width{0};
  uint32_t color_height{0};
  /// Size of the rectified mono images (and of the depth image).
  uint32_t mono_width{0};
  uint32_t mono_height{0};
};

/// CameraInfo for each image mjpeg_node publishes, without header.
struct OakCameraInfo
{
  /// Colour on CAM_A, unrectified.
  sensor_msgs::msg::CameraInfo color;
  /// Rectified left (CAM_B) and right (CAM_C).
  sensor_msgs::msg::CameraInfo left;
  sensor_msgs::msg::CameraInfo right;
  /// The on-device depth; mjpeg_node aligns it to the rectified left camera.
  sensor_msgs::msg::CameraInfo depth;
  /// Things in the calibration that look wrong or do not fit into CameraInfo.
  std::vector<std::string> warnings;
};

/// Converts the OAK's calibration (from `device->readCalibration()`) for the
/// streams mjpeg_node configures. Needs no device.
///
/// - Colour: CAM_A intrinsics scaled to the colour size, its distortion.
/// - Left/right: the OAK rectifies both mono images onto the right camera's
///   intrinsics, so both get CAM_C's intrinsics at the mono size; the
///   baseline is the length of the calibrated CAM_B -> CAM_C translation.
/// - Depth: the rectified left camera.
///
/// @throws std::runtime_error for a camera model CameraInfo cannot express.
OakCameraInfo oak_camera_info(const dai::CalibrationHandler & calib, const OakStreamSizes & sizes);

}  // namespace pilsbot_oakd

#endif  // PILSBOT_OAKD__OAK_CALIBRATION_HPP_
