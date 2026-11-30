// Copyright 2026 The mavros Authors, All rights reserved.
// Licensed under the terms in the top-level LICENSE.md of the mavros repository.

// LOCAL_POSITION_NED_COV is NED; pose/accel are published as ENU and twist as base_link.
// Expected values below come from diag(1,4,9), diag(16,25,36), diag(49,64,81) in NED.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "mavros/mavros_uas.hpp"
#include "mavros/plugin.hpp"
#include "mavros_msgs/msg/mavlink.hpp"

#include "test_plugin_helpers.hpp"
#include "../src/plugins/imu.cpp"             // NOLINT(build/include)
#include "../src/plugins/local_position.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;
using mavlink::common::msg::ATTITUDE_QUATERNION_COV;
using mavlink::common::msg::LOCAL_POSITION_NED_COV;

namespace
{

//! Index of (row, col) in a 9x9 covariance packed as a MAVLink upper-right triangle.
size_t urt9(size_t row, size_t col)
{
  const size_t i = std::max(row, col);
  const size_t j = std::min(row, col);
  size_t idx = 0;
  for (size_t k = 0; k < j; ++k) {
    idx += 9 - k;
  }
  return idx + (i - j);
}

//! Element (row, col) of a row-major 6x6 covariance.
double at6(const std::array<double, 36> & cov, size_t row, size_t col)
{
  return cov[row * 6 + col];
}

}  // namespace

class LocalPositionCovarianceTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::std_plugins::IMUPlugin> imu;
  std::shared_ptr<mavros::std_plugins::LocalPositionPlugin> local_position;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::shared_ptr<TopicCapture<sensor_msgs::msg::Imu>> imu_data;
  std::shared_ptr<TopicCapture<nav_msgs::msg::Odometry>> odom;
  std::shared_ptr<TopicCapture<geometry_msgs::msg::AccelWithCovarianceStamped>> accel;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);

    imu = std::make_shared<mavros::std_plugins::IMUPlugin>(uas.get());
    local_position = std::make_shared<mavros::std_plugins::LocalPositionPlugin>(uas.get());
    register_plugin(uas, imu);
    register_plugin(uas, local_position);

    imu_data = mavros::uas::capture_topic<sensor_msgs::msg::Imu>(
      imu->get_node(), "~/data", subs, rclcpp::SensorDataQoS());
    odom = mavros::uas::capture_topic<nav_msgs::msg::Odometry>(
      local_position->get_node(), "~/odom", subs, rclcpp::SensorDataQoS());
    accel = mavros::uas::capture_topic<geometry_msgs::msg::AccelWithCovarianceStamped>(
      local_position->get_node(), "~/accel", subs, rclcpp::SensorDataQoS());

    add_node(uas);
    add_node(imu->get_node());
    add_node(local_position->get_node());
    start_spin();

    ASSERT_TRUE(mavros::uas::wait_connected(subs));
  }

  void TearDown() override
  {
    stop_spin();
  }

  void inject(const mavlink::Message & m)
  {
    auto mmsg = convert_message(m);
    mmsg.sysid = FCU_SYSTEM;
    mmsg.compid = FCU_COMPONENT;
    route(uas, &mmsg, mavconn::Framing::ok);
  }

  static ATTITUDE_QUATERNION_COV attitude(float w, float z)
  {
    ATTITUDE_QUATERNION_COV a{};
    a.time_usec = 1000000;
    a.q = {w, 0.0f, 0.0f, z};
    a.covariance = {
      0.01f, 0.0f, 0.0f,
      0.0f, 0.01f, 0.0f,
      0.0f, 0.0f, 0.01f,
    };
    return a;
  }

  //! Store a level ENU attitude heading @a yaw rad from East, scaled to @a norm.
  void set_attitude_enu(double yaw, double norm = 1.0)
  {
    sensor_msgs::msg::Imu imu;
    imu.orientation.z = norm * std::sin(yaw / 2.0);
    imu.orientation.w = norm * std::cos(yaw / 2.0);
    uas->data.update_attitude_imu_enu(imu);
  }

  /**
   * local_position_cov() plus an x/z (0.7), vx/vz (0.3) and ax/az (0.2)
   * correlation that the z sign flip of NED -> ENU must negate.
   */
  static LOCAL_POSITION_NED_COV correlated_cov(uint64_t time_usec)
  {
    auto p = local_position_cov(time_usec);
    p.covariance[urt9(0, 2)] = 0.7f;   // x/z
    p.covariance[urt9(3, 5)] = 0.3f;   // vx/vz
    p.covariance[urt9(6, 8)] = 0.2f;   // ax/az
    return p;
  }

  static LOCAL_POSITION_NED_COV local_position_cov(uint64_t time_usec)
  {
    LOCAL_POSITION_NED_COV p{};
    p.time_usec = time_usec;
    p.x = 1.0f;
    p.y = 2.0f;
    p.z = -3.0f;
    p.vx = 1.0f;  // North, 1 m/s
    p.vy = 0.0f;
    p.vz = 0.0f;
    p.covariance.fill(0.0f);
    p.covariance[0] = 1.0f;    // x (north)
    p.covariance[9] = 4.0f;    // y (east)
    p.covariance[17] = 9.0f;   // z (down)
    p.covariance[24] = 16.0f;  // vx (north)
    p.covariance[30] = 25.0f;  // vy (east)
    p.covariance[35] = 36.0f;  // vz (down)
    p.covariance[39] = 49.0f;  // ax (north)
    p.covariance[42] = 64.0f;  // ay (east)
    p.covariance[44] = 81.0f;  // az (down)
    return p;
  }
};

// Pose is published in ENU: ENU x = NED y, ENU y = NED x.
TEST_F(LocalPositionCovarianceTest, pose_covariance_is_expressed_in_enu)
{
  inject(attitude(1.0f, 0.0f));
  inject(local_position_cov(2000000));

  ASSERT_TRUE(odom->wait_for(1));
  const auto o = odom->snapshot().back();

  EXPECT_DOUBLE_EQ(o.pose.covariance[0], 4.0) << "ENU x variance must be NED y";
  EXPECT_DOUBLE_EQ(o.pose.covariance[7], 1.0) << "ENU y variance must be NED x";
  EXPECT_DOUBLE_EQ(o.pose.covariance[14], 9.0) << "ENU z variance must be NED z";
}

// Acceleration is published in ENU as well.
TEST_F(LocalPositionCovarianceTest, accel_covariance_is_expressed_in_enu)
{
  inject(attitude(1.0f, 0.0f));
  inject(local_position_cov(2000000));

  ASSERT_TRUE(accel->wait_for(1));
  const auto a = accel->snapshot().back();

  EXPECT_DOUBLE_EQ(a.accel.covariance[0], 64.0) << "ENU x variance must be NED y";
  EXPECT_DOUBLE_EQ(a.accel.covariance[7], 49.0) << "ENU y variance must be NED x";
  EXPECT_DOUBLE_EQ(a.accel.covariance[14], 81.0) << "ENU z variance must be NED z";
}

// A 45 degree yaw makes the ENU-to-body rotation non-identity and adds
// off-diagonal terms, so this covers the rotation direction as well.
TEST_F(LocalPositionCovarianceTest, twist_covariance_is_expressed_in_body_frame)
{
  inject(attitude(0.92387953f, 0.38268343f));  // yaw +45 deg, nose North-East
  ASSERT_TRUE(imu_data->wait_for(1));

  inject(local_position_cov(3000000));
  ASSERT_TRUE(odom->wait_for(1));
  const auto o = odom->snapshot().back();

  // North velocity split equally between body x (North-East) and body y (North-West).
  EXPECT_NEAR(o.twist.twist.linear.x, std::sqrt(0.5), 1e-6) << "body x velocity";
  EXPECT_NEAR(o.twist.twist.linear.y, std::sqrt(0.5), 1e-6) << "body y velocity";

  // ENU diag(25,16,36) rotated into base_link FLU at 45 degrees.
  EXPECT_NEAR(o.twist.covariance[0], 20.5, 1e-6) << "body x variance";
  EXPECT_NEAR(o.twist.covariance[7], 20.5, 1e-6) << "body y variance";
  EXPECT_NEAR(o.twist.covariance[14], 36.0, 1e-6) << "body z (Up) variance";
  EXPECT_NEAR(o.twist.covariance[1], -4.5, 1e-6) << "body xy covariance";
  EXPECT_NEAR(o.twist.covariance[6], -4.5, 1e-6) << "body yx covariance";
}

// NaN in covariance[0] means unknown; the marker must not move to [7].
TEST_F(LocalPositionCovarianceTest, unknown_covariance_is_published_as_unknown)
{
  inject(attitude(1.0f, 0.0f));

  auto p = local_position_cov(2000000);
  p.covariance[0] = std::numeric_limits<float>::quiet_NaN();
  inject(p);

  ASSERT_TRUE(odom->wait_for(1));
  const auto o = odom->snapshot().back();

  for (size_t idx = 0; idx < o.pose.covariance.size(); idx++) {
    EXPECT_TRUE(std::isfinite(o.pose.covariance[idx])) << "pose index " << idx;
  }
  // The marker covers the whole message: velocity and acceleration blocks are
  // unknown too, even though their own elements are finite.
  for (size_t idx = 0; idx < o.twist.covariance.size(); idx++) {
    EXPECT_DOUBLE_EQ(o.twist.covariance[idx], 0.0) << "twist index " << idx;
  }
  EXPECT_DOUBLE_EQ(o.pose.covariance[0], 0.0);
  EXPECT_DOUBLE_EQ(o.pose.covariance[7], 0.0);
  EXPECT_DOUBLE_EQ(o.pose.covariance[14], 0.0);

  ASSERT_TRUE(accel->wait_for(1));
  const auto a = accel->snapshot().back();
  for (size_t idx = 0; idx < a.accel.covariance.size(); idx++) {
    EXPECT_DOUBLE_EQ(a.accel.covariance[idx], 0.0) << "accel index " << idx;
  }
}

// A single non-finite velocity element makes the whole twist block unknown.
TEST_F(LocalPositionCovarianceTest, nonfinite_velocity_block_is_published_as_unknown)
{
  inject(attitude(1.0f, 0.0f));

  auto p = local_position_cov(2000000);
  p.covariance[30] = std::numeric_limits<float>::quiet_NaN();
  inject(p);

  ASSERT_TRUE(odom->wait_for(1));
  const auto o = odom->snapshot().back();

  EXPECT_DOUBLE_EQ(o.pose.covariance[0], 4.0);
  EXPECT_DOUBLE_EQ(o.pose.covariance[7], 1.0);

  for (size_t idx = 0; idx < o.twist.covariance.size(); idx++) {
    EXPECT_TRUE(std::isfinite(o.twist.covariance[idx])) << "twist index " << idx;
    EXPECT_DOUBLE_EQ(o.twist.covariance[idx], 0.0) << "twist index " << idx;
  }

  ASSERT_TRUE(accel->wait_for(1));
  EXPECT_DOUBLE_EQ(accel->snapshot().back().accel.covariance[0], 64.0);
}

// NED x/y swap to ENU y/x, and z changes sign: x/z becomes -(y/z).
TEST_F(LocalPositionCovarianceTest, position_off_diagonal_terms_are_rotated_to_enu)
{
  set_attitude_enu(0.0);
  inject(correlated_cov(2000000));

  ASSERT_TRUE(odom->wait_for(1));
  const auto cov = odom->snapshot().back().pose.covariance;
  EXPECT_NEAR(at6(cov, 1, 2), -0.7, 1e-6);
  EXPECT_NEAR(at6(cov, 2, 1), -0.7, 1e-6);
  EXPECT_DOUBLE_EQ(at6(cov, 0, 2), 0.0);
  EXPECT_DOUBLE_EQ(at6(cov, 0, 1), 0.0);
}

TEST_F(LocalPositionCovarianceTest, accel_off_diagonal_terms_are_rotated_to_enu)
{
  set_attitude_enu(0.0);
  inject(correlated_cov(2000000));

  ASSERT_TRUE(accel->wait_for(1));
  const auto cov = accel->snapshot().back().accel.covariance;
  EXPECT_NEAR(at6(cov, 1, 2), -0.2, 1e-6);
  EXPECT_NEAR(at6(cov, 2, 1), -0.2, 1e-6);
  EXPECT_DOUBLE_EQ(at6(cov, 0, 2), 0.0);
}

// Heading North, body x is North: the vx/vz term follows the vehicle.
TEST_F(LocalPositionCovarianceTest, twist_off_diagonal_terms_follow_the_vehicle)
{
  set_attitude_enu(M_PI / 2.0);
  inject(correlated_cov(2000000));

  ASSERT_TRUE(odom->wait_for(1));
  const auto cov = odom->snapshot().back().twist.covariance;
  EXPECT_NEAR(at6(cov, 0, 0), 16.0, 1e-6);   // body x = North = NED vx
  EXPECT_NEAR(at6(cov, 1, 1), 25.0, 1e-6);   // body y = West
  EXPECT_NEAR(at6(cov, 2, 2), 36.0, 1e-6);
  EXPECT_NEAR(at6(cov, 0, 2), -0.3, 1e-6);
  EXPECT_NEAR(at6(cov, 1, 2), 0.0, 1e-6);
}

// A non-unit attitude quaternion rotates the covariance like the unit one,
// instead of scaling it.
TEST_F(LocalPositionCovarianceTest, non_unit_attitude_quaternion_is_normalized)
{
  set_attitude_enu(M_PI / 2.0, 2.0);
  inject(correlated_cov(2000000));

  ASSERT_TRUE(odom->wait_for(1));
  const auto cov = odom->snapshot().back().twist.covariance;
  EXPECT_NEAR(at6(cov, 0, 0), 16.0, 1e-6);   // as in twist_off_diagonal_terms_follow_the_vehicle
  EXPECT_NEAR(at6(cov, 1, 1), 25.0, 1e-6);
  EXPECT_NEAR(at6(cov, 2, 2), 36.0, 1e-6);
  EXPECT_NEAR(at6(cov, 0, 2), -0.3, 1e-6);
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
