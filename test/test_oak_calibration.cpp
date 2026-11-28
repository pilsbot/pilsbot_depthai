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

// An OAK-D-like calibration (the mono pair is OV9282, calibrated at
// 1280x800, so 400p is a plain 2x scale): colour on CAM_A at 1920x1080, mono
// pair on CAM_B (left) and CAM_C (right), the right camera 7.5 cm to the
// right of the left one. The robot's OAK-D Lite case is in
// oak_d_lite_mono_calibration().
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

// The robot's OAK-D Lite: the OV7251 mono pair is calibrated at 640x480, so
// the default 400p stream is a 480 -> 400 centre crop, not a scale.
dai::CalibrationHandler oak_d_lite_mono_calibration()
{
  auto calib = oak_calibration();
  calib.setCameraIntrinsics(
    CameraBoardSocket::CAM_B, {{455, 0, 322}, {0, 456, 238}, {0, 0, 1}}, 640, 480);
  calib.setCameraIntrinsics(
    CameraBoardSocket::CAM_C, {{452, 0, 318}, {0, 453, 241}, {0, 0, 1}}, 640, 480);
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

TEST(OakCameraInfo, oak_d_lite_400p_crops_the_480p_calibration_at_the_centre)
{
  // Pins the assumption behind getCameraIntrinsics(socket, w, h): the
  // 640x400 sensor mode is the centre of the 640x480 calibrated image, so
  // fx/fy/cx stay and cy moves up by (480 - 400) / 2 = 40 px. Whether the
  // OV7251 really crops like this is checked on the hardware (PR #5, step 6).
  const auto infos =
    pilsbot_oakd::oak_camera_info(oak_d_lite_mono_calibration(), stream_sizes());

  const std::array<double, 9> k{452, 0, 318, 0, 453, 241 - 40, 0, 0, 1};
  expect_all_near(infos.left.k, k);
  expect_all_near(infos.right.k, k);
  EXPECT_NEAR(infos.right.p[3], -452 * 0.075, kEps);
}

TEST(OakCameraInfo, oak_d_lite_480p_uses_the_calibration_as_is)
{
  auto sizes = stream_sizes();
  sizes.mono_height = 480;  // mono_resolution:=480p

  const auto infos = pilsbot_oakd::oak_camera_info(oak_d_lite_mono_calibration(), sizes);

  const std::array<double, 9> k{452, 0, 318, 0, 453, 241, 0, 0, 1};
  expect_all_near(infos.left.k, k);
}

TEST(OakCameraInfo, depth_info_equals_left)
{
  // Only the CameraInfo side. That the depth image really is aligned to the
  // rectified left camera is setDepthAlign(RECTIFIED_LEFT) in mjpeg_node,
  // which needs the device: covered only by the hardware test (PR #5, step 4).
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

TEST(OakCameraInfo, fisheye_keeps_the_four_equidistant_coefficients)
{
  // depthai itself returns only the first 4 of the 14 stored coefficients for
  // a fisheye camera, so nothing is dropped and nothing is reported.
  auto calib = oak_calibration();
  calib.setCameraType(CameraBoardSocket::CAM_A, dai::CameraModel::Fisheye);
  std::vector<float> d(14, 0.5f);
  d[0] = 0.1f;
  d[1] = 0.2f;
  d[2] = 0.3f;
  d[3] = 0.4f;
  calib.setDistortionCoefficients(CameraBoardSocket::CAM_A, d);

  const auto infos = pilsbot_oakd::oak_camera_info(calib, stream_sizes());

  EXPECT_EQ(infos.color.distortion_model, "equidistant");
  expect_all_near(infos.color.d, std::vector<double>{0.1, 0.2, 0.3, 0.4});
  EXPECT_TRUE(infos.warnings.empty());
}

}  // namespace
