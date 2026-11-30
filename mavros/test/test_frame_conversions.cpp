//
// mavros
// Copyright 2021 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * Test libmavros frame conversion utilities
 */

#include <gtest/gtest.h>
#include <array>
#include <cmath>
#include <limits>

#include "rclcpp/rclcpp.hpp"
#include "mavros/frame_tf.hpp"

using namespace mavros;     // NOLINT

static const double epsilon = 1e-9;
static const double epsilon_f = 1e-6;
// gMock has ability to define array matcher, but there problems with that.
// so trying good old for loop

#define EXPECT_QUATERNION(q1, q2, epsilon) \
  EXPECT_NEAR(q1.w(), q2.w(), epsilon); \
  EXPECT_NEAR(q1.x(), q2.x(), epsilon); \
  EXPECT_NEAR(q1.y(), q2.y(), epsilon); \
  EXPECT_NEAR(q1.z(), q2.z(), epsilon)

/* -*- test general transform function -*- */

TEST(FRAME_TF, transform_static_frame__aircraft_to_baselink_123)
{
  Eigen::Vector3d input(1, 2, 3);
  Eigen::Vector3d expected(1, -2, -3);

  auto out = ftf::detail::transform_static_frame(input, ftf::StaticTF::AIRCRAFT_TO_BASELINK);

  EXPECT_NEAR(expected.x(), out.x(), epsilon);
  EXPECT_NEAR(expected.y(), out.y(), epsilon);
  EXPECT_NEAR(expected.z(), out.z(), epsilon);
}

TEST(FRAME_TF, transform_static_frame__baselink_to_aircraft_123)
{
  Eigen::Vector3d input(1, 2, 3);
  Eigen::Vector3d expected(1, -2, -3);

  auto out = ftf::detail::transform_static_frame(input, ftf::StaticTF::BASELINK_TO_AIRCRAFT);

  EXPECT_NEAR(expected.x(), out.x(), epsilon);
  EXPECT_NEAR(expected.y(), out.y(), epsilon);
  EXPECT_NEAR(expected.z(), out.z(), epsilon);
}

TEST(FRAME_TF, transform_static_frame__enu_to_ned_123)
{
  Eigen::Vector3d input(1, 2, 3);
  Eigen::Vector3d expected(2, 1, -3);

  auto out = ftf::detail::transform_static_frame(input, ftf::StaticTF::ENU_TO_NED);

  EXPECT_NEAR(expected.x(), out.x(), epsilon);
  EXPECT_NEAR(expected.y(), out.y(), epsilon);
  EXPECT_NEAR(expected.z(), out.z(), epsilon);
}

TEST(FRAME_TF, transform_static_frame__ned_to_enu_123)
{
  Eigen::Vector3d input(1, 2, 3);
  Eigen::Vector3d expected(2, 1, -3);

  auto out = ftf::detail::transform_static_frame(input, ftf::StaticTF::NED_TO_ENU);

  EXPECT_NEAR(expected.x(), out.x(), epsilon);
  EXPECT_NEAR(expected.y(), out.y(), epsilon);
  EXPECT_NEAR(expected.z(), out.z(), epsilon);
}

TEST(FRAME_TF, transform_static_frame__ecef_to_enu_123_00)
{
  Eigen::Vector3d input(1, 2, 3);
  Eigen::Vector3d map_origin(0, 0, 0);
  Eigen::Vector3d expected(2, 3, 1);

  auto out = ftf::detail::transform_static_frame(input, map_origin, ftf::StaticEcefTF::ECEF_TO_ENU);

  EXPECT_NEAR(expected.x(), out.x(), epsilon);
  EXPECT_NEAR(expected.y(), out.y(), epsilon);
  EXPECT_NEAR(expected.z(), out.z(), epsilon);
}

TEST(FRAME_TF, transform_static_frame__enu_to_ecef_123_00)
{
  Eigen::Vector3d input(1, 2, 3);
  Eigen::Vector3d map_origin(0, 0, 0);
  Eigen::Vector3d expected(3, 1, 2);

  auto out = ftf::detail::transform_static_frame(input, map_origin, ftf::StaticEcefTF::ENU_TO_ECEF);

  EXPECT_NEAR(expected.x(), out.x(), epsilon);
  EXPECT_NEAR(expected.y(), out.y(), epsilon);
  EXPECT_NEAR(expected.z(), out.z(), epsilon);
}

TEST(FRAME_TF, transform_static_frame__ecef_to_enu_123_4030)
{
  Eigen::Vector3d input(1, 2, 3);
  Eigen::Vector3d map_origin(40, 30, 0);
  Eigen::Vector3d expected(1.23205080756887, 1.09867532044397, 3.35782122034753);

  auto out = ftf::detail::transform_static_frame(input, map_origin, ftf::StaticEcefTF::ECEF_TO_ENU);

  EXPECT_NEAR(expected.x(), out.x(), epsilon);
  EXPECT_NEAR(expected.y(), out.y(), epsilon);
  EXPECT_NEAR(expected.z(), out.z(), epsilon);
}

TEST(FRAME_TF, transform_static_frame__enu_to_ecef_123_4030)
{
  Eigen::Vector3d input(1, 2, 3);
  Eigen::Vector3d map_origin(40, 30, 0);
  Eigen::Vector3d expected(0.3769010460539777, 1.37230445877637, 3.46045171529757);

  auto out = ftf::detail::transform_static_frame(input, map_origin, ftf::StaticEcefTF::ENU_TO_ECEF);

  EXPECT_NEAR(expected.x(), out.x(), epsilon);
  EXPECT_NEAR(expected.y(), out.y(), epsilon);
  EXPECT_NEAR(expected.z(), out.z(), epsilon);
}

TEST(FRAME_TF, quaternion_transforms__ned_to_ned_123)
{
  auto input_aircraft_ned_orient = ftf::quaternion_from_rpy(1.0, 2.0, 3.0);
  auto aircraft_enu_orient = ftf::transform_orientation_ned_enu(input_aircraft_ned_orient);
  auto baselink_enu_orient = ftf::transform_orientation_aircraft_baselink(aircraft_enu_orient);
  aircraft_enu_orient = ftf::transform_orientation_baselink_aircraft(baselink_enu_orient);
  auto output_aircraft_ned = ftf::transform_orientation_enu_ned(aircraft_enu_orient);

  EXPECT_QUATERNION(input_aircraft_ned_orient, output_aircraft_ned, epsilon);
}

#if 0
// not implemented
TEST(FRAME_TF, transform_static_frame__quaterniond_123)
{
  auto input = ftf::quaternion_from_rpy(1.0, 2.0, 3.0);
  auto expected = ftf::quaternion_from_rpy(1.0, -2.0, -3.0);

  ftf::TRANSFORM_TYPE enu_sensor = ftf::PLATFORM_TO_ENU;
  auto out = ftf::transform_frame(input, enu_sensor);

  EXPECT_QUATERNION(expected, out, epsilon);
}
#endif

TEST(FRAME_TF, transform_frame__covariance3x3)
{
  ftf::Covariance3d input = {{
    1.0, 2.0, 3.0,
    4.0, 5.0, 6.0,
    7.0, 8.0, 9.0
  }};

  // Rotation quaternion of PI around x axis
  const auto q = Eigen::Quaterniond(
    Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX())
  );

  /* Calculated as:
   *
   * R * input * R.transpose()
   *
   * with:
   *
   *                            | 1  0  0 |
   * R = q.toRotationMatrix() = | 0 -1  0 |
   *                            | 0  0 -1 |
   */
  ftf::Covariance3d expected = {{
    1.0, -2.0, -3.0,
    -4.0, 5.0, 6.0,
    -7.0, 8.0, 9.0
  }};

  auto out = ftf::detail::transform_frame(input, q);

  for (size_t idx = 0; idx < expected.size(); idx++) {
    SCOPED_TRACE(idx);
    EXPECT_NEAR(expected[idx], out[idx], epsilon);
  }
}

TEST(FRAME_TF, transform_frame__covariance3x3_ignores_quaternion_norm)
{
  ftf::Covariance3d input = {{
    25.0, 0.0, 0.0,
    0.0, 16.0, 0.0,
    0.0, 0.0, 36.0
  }};

  Eigen::Quaterniond q(Eigen::AngleAxisd(M_PI_2, Eigen::Vector3d::UnitZ()));
  q.coeffs() *= 0.9;

  // A 90 degree yaw swaps x and y; the norm must not scale the result.
  ftf::Covariance3d expected = {{
    16.0, 0.0, 0.0,
    0.0, 25.0, 0.0,
    0.0, 0.0, 36.0
  }};

  auto out = ftf::detail::transform_frame(input, q);

  for (size_t idx = 0; idx < expected.size(); idx++) {
    SCOPED_TRACE(idx);
    EXPECT_NEAR(expected[idx], out[idx], epsilon);
  }
}

TEST(FRAME_TF, transform_frame__covariance6x6)
{
  ftf::Covariance6d input = {{
    1.0, 2.0, 3.0, 4.0, 5.0, 6.0,
    7.0, 8.0, 9.0, 10.0, 11.0, 12.0,
    13.0, 14.0, 15.0, 16.0, 17.0, 18.0,
    19.0, 20.0, 21.0, 22.0, 23.0, 24.0,
    25.0, 26.0, 27.0, 28.0, 29.0, 30.0,
    31.0, 32.0, 33.0, 34.0, 35.0, 36.0
  }};

  // Rotation quaternion of PI around x axis
  const auto q = Eigen::Quaterniond(
    Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(0.0, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX())
  );

  /* Calculated as:
   *
   * R6 * input * R6.transpose()
   *
   * with:
   *
   *      | R  0 |
   * R6 = | 0  R |
   *
   *                            | 1  0  0 |
   * R = q.toRotationMatrix() = | 0 -1  0 |
   *                            | 0  0 -1 |
   */
  ftf::Covariance6d expected = {{
    1.0, -2.0, -3.0, 4.0, -5.0, -6.0,
    -7.0, 8.0, 9.0, -10.0, 11.0, 12.0,
    -13.0, 14.0, 15.0, -16.0, 17.0, 18.0,
    19.0, -20.0, -21.0, 22.0, -23.0, -24.0,
    -25.0, 26.0, 27.0, -28.0, 29.0, 30.0,
    -31.0, 32.0, 33.0, -34.0, 35.0, 36.0
  }};

  auto out = ftf::detail::transform_frame(input, q);

  for (size_t idx = 0; idx < expected.size(); idx++) {
    SCOPED_TRACE(idx);
    EXPECT_NEAR(expected[idx], out[idx], epsilon);
  }
}

TEST(FRAME_TF, calculate_velocity_ned__axes)
{
  const Eigen::Vector3d map_origin(0.0, 0.0, 0.0);
  const Eigen::Vector3d previous_ecef = Eigen::Vector3d::Zero();

  const auto north = ftf::calculate_velocity_ned(
    Eigen::Vector3d(0.0, 0.0, 2.0), previous_ecef, 2.0, map_origin);
  EXPECT_NEAR(north.x(), 1.0, epsilon);
  EXPECT_NEAR(north.y(), 0.0, epsilon);
  EXPECT_NEAR(north.z(), 0.0, epsilon);

  const auto east = ftf::calculate_velocity_ned(
    Eigen::Vector3d(0.0, 2.0, 0.0), previous_ecef, 2.0, map_origin);
  EXPECT_NEAR(east.x(), 0.0, epsilon);
  EXPECT_NEAR(east.y(), 1.0, epsilon);
  EXPECT_NEAR(east.z(), 0.0, epsilon);

  const auto up = ftf::calculate_velocity_ned(
    Eigen::Vector3d(2.0, 0.0, 0.0), previous_ecef, 2.0, map_origin);
  EXPECT_NEAR(up.x(), 0.0, epsilon);
  EXPECT_NEAR(up.y(), 0.0, epsilon);
  EXPECT_NEAR(up.z(), -1.0, epsilon);
}

TEST(FRAME_TF, calculate_velocity_ned__non_increasing_timestamp)
{
  const Eigen::Vector3d current_ecef(1.0, 2.0, 3.0);
  const Eigen::Vector3d previous_ecef = Eigen::Vector3d::Zero();
  const Eigen::Vector3d map_origin(0.0, 0.0, 0.0);

  EXPECT_TRUE(
    ftf::calculate_velocity_ned(
      current_ecef, previous_ecef, 0.0, map_origin).isZero());
  EXPECT_TRUE(
    ftf::calculate_velocity_ned(
      current_ecef, previous_ecef, -1.0, map_origin).isZero());
}

TEST(FRAME_TF, course_over_ground_clockwise_from_north)
{
  EXPECT_EQ(
    ftf::course_over_ground_cdeg(Eigen::Vector3d(0.0, 0.0, 0.0)), 0);
  EXPECT_EQ(
    ftf::course_over_ground_cdeg(Eigen::Vector3d(1.0, 0.0, 0.0)), 0);
  EXPECT_EQ(
    ftf::course_over_ground_cdeg(Eigen::Vector3d(1.0, 1.0, 0.0)), 4500);
  EXPECT_EQ(
    ftf::course_over_ground_cdeg(Eigen::Vector3d(0.0, 1.0, 0.0)), 9000);
  EXPECT_EQ(
    ftf::course_over_ground_cdeg(Eigen::Vector3d(-1.0, 0.0, 0.0)), 18000);
  EXPECT_EQ(
    ftf::course_over_ground_cdeg(Eigen::Vector3d(0.0, -1.0, 0.0)), 27000);
}

TEST(FRAME_TF, covariance_block)
{
  ftf::Covariance9d input{};
  for (size_t idx = 0; idx < input.size(); idx++) {
    input[idx] = static_cast<double>(idx);
  }

  // Row-major 9x9: element (row, col) is row * 9 + col.
  const auto velocity = ftf::covariance_block(input, 3);
  for (size_t row = 0; row < 3; row++) {
    for (size_t col = 0; col < 3; col++) {
      SCOPED_TRACE(row * 3 + col);
      EXPECT_EQ(velocity[row * 3 + col], input[(row + 3) * 9 + (col + 3)]);
    }
  }

  EXPECT_EQ(ftf::covariance_block(input, 0)[0], 0.0);
  EXPECT_EQ(ftf::covariance_block(input, 6)[8], 80.0);
}

TEST(FRAME_TF, covariance_is_finite)
{
  ftf::Covariance3d cov{};
  EXPECT_TRUE(ftf::covariance_is_finite(cov));

  cov[5] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(ftf::covariance_is_finite(cov));

  cov[5] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(ftf::covariance_is_finite(cov));
}

TEST(FRAME_TF, mavlink_to_attitude_covariance__valid)
{
  const std::array<float, 9> msg = {
    0.01f, 0.004f, 0.0f, 0.004f, 0.02f, 0.005f, 0.0f, 0.005f, 0.03f};
  const auto cov = ftf::mavlink_to_attitude_covariance(msg);
  ASSERT_TRUE(cov.has_value());
  for (size_t i = 0; i < msg.size(); ++i) {
    EXPECT_FLOAT_EQ((*cov)[i], msg[i]) << "index " << i;
  }
}

TEST(FRAME_TF, mavlink_to_attitude_covariance__unknown)
{
  std::array<float, 9> msg = {0.01f, 0.0f, 0.0f, 0.0f, 0.02f, 0.0f, 0.0f, 0.0f, 0.03f};

  auto nan_first = msg;
  nan_first[0] = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(ftf::mavlink_to_attitude_covariance(nan_first).has_value());

  std::array<float, 9> zeros{};
  EXPECT_FALSE(ftf::mavlink_to_attitude_covariance(zeros).has_value());

  auto negative_yaw = msg;
  negative_yaw[8] = -0.03f;
  EXPECT_FALSE(ftf::mavlink_to_attitude_covariance(negative_yaw).has_value());

  auto inf_pitch = msg;
  inf_pitch[4] = std::numeric_limits<float>::infinity();
  EXPECT_FALSE(ftf::mavlink_to_attitude_covariance(inf_pitch).has_value());
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
