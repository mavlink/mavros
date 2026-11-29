// Copyright 2026 The mavros Authors, All rights reserved.
// Licensed under the terms in the top-level LICENSE.md of the mavros repository.

// LOCAL_POSITION_NED_COV is NED; pose/accel are published as ENU and twist as base_link.
// Expected values below come from diag(1,4,9), diag(16,25,36), diag(49,64,81) in NED.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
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

// With the nose pointing East, body x is East and body y is North: the body
// twist covariance must rotate with the attitude, not copy the NED diagonal.
TEST_F(LocalPositionCovarianceTest, twist_covariance_is_expressed_in_body_frame)
{
  const float s = std::sqrt(0.5f);
  inject(attitude(s, s));  // yaw +90 deg, nose East
  ASSERT_TRUE(imu_data->wait_for(1));

  inject(local_position_cov(3000000));
  ASSERT_TRUE(odom->wait_for(1));
  const auto o = odom->snapshot().back();

  // The attitude was applied to the data: North is body +y when the nose is East.
  EXPECT_NEAR(o.twist.twist.linear.x, 0.0, 1e-6) << "body x (East) velocity";
  EXPECT_NEAR(o.twist.twist.linear.y, 1.0, 1e-6) << "body y (North) velocity";

  EXPECT_DOUBLE_EQ(o.twist.covariance[0], 25.0) << "body x (East) variance";
  EXPECT_DOUBLE_EQ(o.twist.covariance[7], 16.0) << "body y (North) variance";
  EXPECT_DOUBLE_EQ(o.twist.covariance[14], 36.0) << "body z (Down) variance";
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
