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

#include <array>
#include <stdexcept>
#include <vector>

#include "pilsbot_oakd/camera_info.hpp"

namespace
{

using pilsbot_oakd::DistortionModel;
using pilsbot_oakd::Intrinsics;

constexpr double kEps = 1e-9;

const std::array<double, 9> kIdentity{1, 0, 0, 0, 1, 0, 0, 0, 1};

// A 1280x720 colour camera.
Intrinsics colour_intrinsics()
{
  Intrinsics in;
  in.width = 1280;
  in.height = 720;
  in.k = {1000.5, 0, 641.25, 0, 1001.5, 359.75, 0, 0, 1};
  return in;
}

// The rectified mono pair at 640x400.
Intrinsics rectified_intrinsics()
{
  Intrinsics in;
  in.width = 640;
  in.height = 400;
  in.k = {451.5, 0, 318.25, 0, 452.0, 201.5, 0, 0, 1};
  return in;
}

template<typename A, typename B>
void expect_all_near(const A & actual, const B & expected)
{
  ASSERT_EQ(actual.size(), expected.size());
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_NEAR(actual[i], expected[i], kEps) << "index " << i;
  }
}

TEST(RawCameraInfo, rational_polynomial_keeps_k_and_the_first_eight_coefficients)
{
  // depthai hands out 14 coefficients for the perspective model:
  // k1,k2,p1,p2,k3,k4,k5,k6,s1,s2,s3,s4,tx,ty. ROS' rational_polynomial has 8.
  const std::vector<double> d{
    -0.1, 0.02, 0.001, -0.002, 0.003, 0.4, 0.05, 0.006, 0, 0, 0, 0, 0, 0};

  const auto info = pilsbot_oakd::raw_camera_info(
    colour_intrinsics(), DistortionModel::kRationalPolynomial, d);

  EXPECT_EQ(info.width, 1280u);
  EXPECT_EQ(info.height, 720u);
  EXPECT_EQ(info.distortion_model, "rational_polynomial");
  expect_all_near(info.d, std::vector<double>(d.begin(), d.begin() + 8));
  expect_all_near(info.k, colour_intrinsics().k);
  expect_all_near(info.r, kIdentity);
  const std::array<double, 12> p{1000.5, 0, 641.25, 0, 0, 1001.5, 359.75, 0, 0, 0, 1, 0};
  expect_all_near(info.p, p);
  EXPECT_EQ(info.binning_x, 0u);
  EXPECT_EQ(info.binning_y, 0u);
}

TEST(RawCameraInfo, equidistant_keeps_four_coefficients)
{
  const std::vector<double> d{0.1, -0.02, 0.003, -0.0004};

  const auto info = pilsbot_oakd::raw_camera_info(
    colour_intrinsics(), DistortionModel::kEquidistant, d);

  EXPECT_EQ(info.distortion_model, "equidistant");
  expect_all_near(info.d, d);
}

TEST(RawCameraInfo, keeps_as_many_coefficients_as_distortion_coefficient_count)
{
  // oak_calibration.cpp warns about the coefficients beyond this count, so
  // the warning and the truncation agree.
  const std::vector<double> d(14, 0.01);
  for (const auto model : {DistortionModel::kRationalPolynomial, DistortionModel::kEquidistant}) {
    const auto info = pilsbot_oakd::raw_camera_info(colour_intrinsics(), model, d);
    EXPECT_EQ(info.d.size(), pilsbot_oakd::distortion_coefficient_count(model));
  }
  EXPECT_EQ(pilsbot_oakd::distortion_coefficient_count(DistortionModel::kRationalPolynomial), 8u);
  EXPECT_EQ(pilsbot_oakd::distortion_coefficient_count(DistortionModel::kEquidistant), 4u);
}

TEST(RawCameraInfo, too_few_coefficients_are_rejected)
{
  EXPECT_THROW(
    pilsbot_oakd::raw_camera_info(
      colour_intrinsics(), DistortionModel::kRationalPolynomial, {0.1, 0.2, 0.3, 0.4, 0.5}),
    std::invalid_argument);
  EXPECT_THROW(
    pilsbot_oakd::raw_camera_info(
      colour_intrinsics(), DistortionModel::kEquidistant, {0.1, 0.2, 0.3}),
    std::invalid_argument);
}

TEST(RectifiedStereoCameraInfo, left_is_the_reference_camera)
{
  const auto stereo = pilsbot_oakd::rectified_stereo_camera_info(rectified_intrinsics(), 0.075);
  const auto & left = stereo.left;

  EXPECT_EQ(left.width, 640u);
  EXPECT_EQ(left.height, 400u);
  // The images are already rectified: no distortion, no rotation.
  EXPECT_EQ(left.distortion_model, "plumb_bob");
  expect_all_near(left.d, std::vector<double>(5, 0.0));
  expect_all_near(left.r, kIdentity);
  expect_all_near(left.k, rectified_intrinsics().k);
  const std::array<double, 12> p{451.5, 0, 318.25, 0, 0, 452.0, 201.5, 0, 0, 0, 1, 0};
  expect_all_near(left.p, p);
}

TEST(RectifiedStereoCameraInfo, right_carries_the_baseline_as_minus_fx_times_baseline)
{
  const auto stereo = pilsbot_oakd::rectified_stereo_camera_info(rectified_intrinsics(), 0.075);
  const auto & right = stereo.right;

  EXPECT_EQ(right.width, 640u);
  EXPECT_EQ(right.height, 400u);
  EXPECT_EQ(right.distortion_model, "plumb_bob");
  expect_all_near(right.d, std::vector<double>(5, 0.0));
  expect_all_near(right.r, kIdentity);
  expect_all_near(right.k, rectified_intrinsics().k);
  // P[3] = Tx = -fx * baseline (ROS CameraInfo convention, stereo_image_proc).
  const std::array<double, 12> p{
    451.5, 0, 318.25, -451.5 * 0.075, 0, 452.0, 201.5, 0, 0, 0, 1, 0};
  expect_all_near(right.p, p);
  EXPECT_LT(right.p[3], 0.0);
}

TEST(RectifiedStereoCameraInfo, non_positive_baseline_is_rejected)
{
  EXPECT_THROW(
    pilsbot_oakd::rectified_stereo_camera_info(rectified_intrinsics(), 0.0),
    std::invalid_argument);
  EXPECT_THROW(
    pilsbot_oakd::rectified_stereo_camera_info(rectified_intrinsics(), -0.075),
    std::invalid_argument);
}

TEST(Stamped, copies_the_image_header)
{
  std_msgs::msg::Header header;
  header.stamp.sec = 42;
  header.stamp.nanosec = 4711;
  header.frame_id = "oak_left_camera_optical_frame";

  const auto stereo = pilsbot_oakd::rectified_stereo_camera_info(rectified_intrinsics(), 0.075);
  const auto info = pilsbot_oakd::stamped(stereo.left, header);

  EXPECT_EQ(info.header, header);
  expect_all_near(info.p, stereo.left.p);
}

}  // namespace
