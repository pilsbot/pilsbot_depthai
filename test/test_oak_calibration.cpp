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

// The OAK calibration is built in memory with CalibrationHandler's setters,
// so these tests need no device.

#include <gtest/gtest.h>

#include <array>
#include <vector>

#include <depthai/device/CalibrationHandler.hpp>

#include "pilsbot_oakd/oak_calibration.hpp"

namespace
{

using dai::CameraBoardSocket;

constexpr double kEps = 1e-4;  // depthai stores floats

const std::vector<std::vector<float>> kNoRotation{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

const std::vector<float> kColourD{
  -0.1f, 0.02f, 0.001f, -0.002f, 0.003f, 0.4f, 0.05f, 0.006f, 0, 0, 0, 0, 0, 0};

// An OAK-D Lite-like calibration: colour on CAM_A at 1920x1080, mono pair on
// CAM_B (left) and CAM_C (right) at 1280x800, the right camera 7.5 cm to the
// right of the left one.
dai::CalibrationHandler oak_calibration(std::vector<float> left_to_right_cm = {-7.5f, 0, 0})
{
  dai::CalibrationHandler calib;

  calib.setCameraIntrinsics(
    CameraBoardSocket::CAM_A, {{1500, 0, 960}, {0, 1502, 540}, {0, 0, 1}}, 1920, 1080);
  calib.setDistortionCoefficients(CameraBoardSocket::CAM_A, kColourD);
  calib.setCameraType(CameraBoardSocket::CAM_A, dai::CameraModel::Perspective);

  // Left and right intrinsics differ, so the tests see which one is used.
  calib.setCameraIntrinsics(
    CameraBoardSocket::CAM_B, {{860, 0, 650}, {0, 862, 410}, {0, 0, 1}}, 1280, 800);
  calib.setDistortionCoefficients(CameraBoardSocket::CAM_B, std::vector<float>(14, 0.01f));
  calib.setCameraType(CameraBoardSocket::CAM_B, dai::CameraModel::Perspective);

  calib.setCameraIntrinsics(
    CameraBoardSocket::CAM_C, {{900, 0, 640}, {0, 902, 400}, {0, 0, 1}}, 1280, 800);
  calib.setDistortionCoefficients(CameraBoardSocket::CAM_C, std::vector<float>(14, 0.02f));
  calib.setCameraType(CameraBoardSocket::CAM_C, dai::CameraModel::Perspective);

  calib.setCameraExtrinsics(
    CameraBoardSocket::CAM_B, CameraBoardSocket::CAM_C, kNoRotation, left_to_right_cm,
    {-7.5f, 0, 0});
  calib.setStereoLeft(CameraBoardSocket::CAM_B, kNoRotation);
  calib.setStereoRight(CameraBoardSocket::CAM_C, kNoRotation);
  return calib;
}

pilsbot_oakd::OakStreamSizes stream_sizes()
{
  pilsbot_oakd::OakStreamSizes sizes;
  sizes.color_width = 1280;  // 1080p with ISP scale 2/3
  sizes.color_height = 720;
  sizes.mono_width = 640;  // half of the calibrated size
  sizes.mono_height = 400;
  return sizes;
}

template<typename A, typename B>
void expect_all_near(const A & actual, const B & expected)
{
  ASSERT_EQ(actual.size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_NEAR(actual[i], expected[i], kEps) << "index " << i;
  }
}

TEST(OakCameraInfo, colour_is_the_raw_cam_a_scaled_to_the_isp_output)
{
  const auto infos = pilsbot_oakd::oak_camera_info(oak_calibration(), stream_sizes());
  const auto & colour = infos.color;

  EXPECT_EQ(colour.width, 1280u);
  EXPECT_EQ(colour.height, 720u);
  EXPECT_EQ(colour.distortion_model, "rational_polynomial");
  expect_all_near(colour.d, std::vector<double>(kColourD.begin(), kColourD.begin() + 8));
  // 1920x1080 -> 1280x720 is a plain 2/3 scale.
  const std::array<double, 9> k{1000, 0, 640, 0, 1502.0 * 2 / 3, 360, 0, 0, 1};
  expect_all_near(colour.k, k);
  const std::array<double, 12> p{1000, 0, 640, 0, 0, 1502.0 * 2 / 3, 360, 0, 0, 0, 1, 0};
  expect_all_near(colour.p, p);
}

TEST(OakCameraInfo, rectified_pair_uses_the_right_intrinsics_and_the_calibrated_baseline)
{
  const auto infos = pilsbot_oakd::oak_camera_info(oak_calibration(), stream_sizes());

  // The OAK rectifies both mono images onto the right camera's intrinsics
  // (CalibrationHandler: "Homography of the Left Rectification =
  // Intrinsics_right * rectifiedRotation * inv(Intrinsics_left)").
  const std::array<double, 9> k{450, 0, 320, 0, 451, 200, 0, 0, 1};
  for (const auto * info : {&infos.left, &infos.right}) {
    EXPECT_EQ(info->width, 640u);
    EXPECT_EQ(info->height, 400u);
    EXPECT_EQ(info->distortion_model, "plumb_bob");
    expect_all_near(info->d, std::vector<double>(5, 0.0));
    expect_all_near(info->k, k);
  }
  EXPECT_NEAR(infos.left.p[3], 0.0, kEps);
  // 7.5 cm (depthai reports cm) -> 0.075 m; P[3] = -fx * baseline.
  EXPECT_NEAR(infos.right.p[3], -450 * 0.075, kEps);
  EXPECT_TRUE(infos.warnings.empty());
}

TEST(OakCameraInfo, depth_is_aligned_to_the_rectified_left_camera)
{
  const auto infos = pilsbot_oakd::oak_camera_info(oak_calibration(), stream_sizes());

  EXPECT_EQ(infos.depth, infos.left);
}

TEST(OakCameraInfo, swapped_stereo_pair_is_reported)
{
  // The right camera to the left of the left one: the baseline keeps its
  // ROS sign, but the node has to say that the calibration looks wrong.
  const auto infos = pilsbot_oakd::oak_camera_info(oak_calibration({7.5f, 0, 0}), stream_sizes());

  EXPECT_NEAR(infos.right.p[3], -450 * 0.075, kEps);
  EXPECT_FALSE(infos.warnings.empty());
}

TEST(OakCameraInfo, dropped_distortion_terms_are_reported)
{
  auto calib = oak_calibration();
  auto d = kColourD;
  d[8] = 0.01f;  // s1, thin prism: not representable in rational_polynomial
  calib.setDistortionCoefficients(CameraBoardSocket::CAM_A, d);

  const auto infos = pilsbot_oakd::oak_camera_info(calib, stream_sizes());

  EXPECT_FALSE(infos.warnings.empty());
}

}  // namespace
