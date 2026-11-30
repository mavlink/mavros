//
// mavros
// Copyright 2026 Vishwa (vishwagw), All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * Tests for the wheel_odometry plugin: wheel geometry validation (separation,
 * NaN, radius only with RPM, count beyond the configured wheels), enabling at
 * runtime without a jump, the twist covariance following the geometry, and the
 * odometry frame ids.
 */

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "test_extras_plugin_helpers.hpp"
#include "../src/plugins/wheel_odometry.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;
using mavlink::common::msg::WHEEL_DISTANCE;

class WheelOdometryTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::extra_plugins::WheelOdometryPlugin> plugin;
  rclcpp::Node::SharedPtr node;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::shared_ptr<TopicCapture<nav_msgs::msg::Odometry>> odom;
  uint64_t time_usec = 1000000;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);

    // Odometry is published once a (non-identity) attitude gives the initial yaw.
    sensor_msgs::msg::Imu imu;
    imu.orientation.z = std::sin(0.15);
    imu.orientation.w = std::cos(0.15);
    uas->data.update_attitude_imu_enu(imu);

    plugin = std::make_shared<mavros::extra_plugins::WheelOdometryPlugin>(uas.get());
    register_plugin(uas, plugin);
    node = plugin->get_node();

    odom = mavros::uas::capture_topic<nav_msgs::msg::Odometry>(node, "~/odom", subs);

    add_node(uas);
    add_node(node);
    start_spin();

    ASSERT_TRUE(mavros::uas::wait_connected(subs));
  }

  void TearDown() override
  {
    stop_spin();
  }

  void set(const std::string & name, const rclcpp::ParameterValue & value)
  {
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter(name, value)).successful) << name;
  }

  //! Wheels 0.4 m apart (y = -0.2 / +0.2).
  void set_valid_geometry()
  {
    set("wheel0.y", rclcpp::ParameterValue(-0.2));
    set("wheel1.y", rclcpp::ParameterValue(0.2));
  }

  void inject(const mavlink::Message & m)
  {
    auto mmsg = convert_message(m);
    mmsg.sysid = FCU_SYSTEM;
    mmsg.compid = FCU_COMPONENT;
    route(uas, &mmsg, mavconn::Framing::ok);
  }

  //! WHEEL_DISTANCE for two wheels, 100 ms after the previous one.
  void inject_distance(double left, double right)
  {
    WHEEL_DISTANCE wd{};
    time_usec += 100000;
    wd.time_usec = time_usec;
    wd.count = 2;
    wd.distance[0] = left;
    wd.distance[1] = right;
    inject(wd);
  }

  void inject_rpm(float rpm1, float rpm2)
  {
    mavlink::ardupilotmega::msg::RPM r{};
    r.rpm1 = rpm1;
    r.rpm2 = rpm2;
    inject(r);
    std::this_thread::sleep_for(20ms);   // RPM is stamped with node->now()
  }

  //! No odometry within a short wait.
  void expect_no_odometry()
  {
    std::this_thread::sleep_for(300ms);
    EXPECT_TRUE(odom->snapshot().empty());
  }

  static double planar_distance(const nav_msgs::msg::Odometry & o)
  {
    return std::hypot(o.pose.pose.position.x, o.pose.pose.position.y);
  }
};

TEST_F(WheelOdometryTest, valid_geometry_publishes_odometry)
{
  set_valid_geometry();
  inject_distance(0.0, 0.0);
  inject_distance(0.1, 0.1);   // straight 0.1 m

  ASSERT_TRUE(odom->wait_for(1));
  const auto o = odom->snapshot().front();
  EXPECT_NEAR(planar_distance(o), 0.1, 1e-6);
  EXPECT_EQ(o.header.frame_id, "odom");
  EXPECT_EQ(o.child_frame_id, "base_link");
}

// child_frame_id used to be written into frame_id.
TEST_F(WheelOdometryTest, frame_ids_follow_their_parameters)
{
  set_valid_geometry();
  set("frame_id", rclcpp::ParameterValue("my_odom"));
  set("child_frame_id", rclcpp::ParameterValue("my_base"));
  inject_distance(0.0, 0.0);
  inject_distance(0.1, 0.1);

  ASSERT_TRUE(odom->wait_for(1));
  const auto o = odom->snapshot().front();
  EXPECT_EQ(o.header.frame_id, "my_odom");
  EXPECT_EQ(o.child_frame_id, "my_base");
}

// The default wheel offsets (all 0) have no separation.
TEST_F(WheelOdometryTest, zero_separation_disables_odometry)
{
  inject_distance(0.0, 0.0);
  inject_distance(0.1, 0.1);
  expect_no_odometry();
}

// NaN fails every comparison, so it must be rejected explicitly.
TEST_F(WheelOdometryTest, nan_offset_disables_odometry)
{
  set_valid_geometry();
  set("wheel1.y", rclcpp::ParameterValue(std::numeric_limits<double>::quiet_NaN()));
  inject_distance(0.0, 0.0);
  inject_distance(0.1, 0.1);
  expect_no_odometry();
}

// Fixing the geometry at runtime enables odometry, and the distance driven
// while it was invalid is not integrated as one jump.
TEST_F(WheelOdometryTest, fixed_geometry_enables_odometry_without_a_jump)
{
  inject_distance(0.0, 0.0);
  inject_distance(0.5, 0.5);   // while invalid
  std::this_thread::sleep_for(100ms);
  EXPECT_TRUE(odom->snapshot().empty());

  set_valid_geometry();
  inject_distance(0.6, 0.6);

  ASSERT_TRUE(odom->wait_for(1));
  EXPECT_NEAR(planar_distance(odom->snapshot().front()), 0.1, 1e-6);
}

// Radiuses only convert RPM: a bad radius is fine with WHEEL_DISTANCE.
TEST_F(WheelOdometryTest, radius_is_not_checked_with_wheel_distance)
{
  set_valid_geometry();
  set("wheel0.radius", rclcpp::ParameterValue(0.0));
  inject_distance(0.0, 0.0);
  inject_distance(0.1, 0.1);
  EXPECT_TRUE(odom->wait_for(1));
}

// With use_rpm, a zero or NaN radius disables odometry until it is fixed.
TEST_F(WheelOdometryTest, radius_is_checked_with_rpm)
{
  set("use_rpm", rclcpp::ParameterValue(true));
  set_valid_geometry();
  set("wheel0.radius", rclcpp::ParameterValue(0.0));
  inject_rpm(60.0f, 60.0f);
  inject_rpm(60.0f, 60.0f);
  std::this_thread::sleep_for(300ms);
  EXPECT_TRUE(odom->snapshot().empty());

  set("wheel0.radius", rclcpp::ParameterValue(std::numeric_limits<double>::quiet_NaN()));
  inject_rpm(60.0f, 60.0f);
  std::this_thread::sleep_for(300ms);
  EXPECT_TRUE(odom->snapshot().empty());

  set("wheel0.radius", rclcpp::ParameterValue(0.05));
  inject_rpm(60.0f, 60.0f);
  EXPECT_TRUE(odom->wait_for(1));
}

// Raising count above the wheels configured at startup disables odometry
// instead of reading past the wheel and measurement arrays.
TEST_F(WheelOdometryTest, count_above_configured_wheels_disables_odometry)
{
  set_valid_geometry();
  inject_distance(0.0, 0.0);
  inject_distance(0.1, 0.1);
  ASSERT_TRUE(odom->wait_for(1));

  set("count", rclcpp::ParameterValue(4));
  inject_distance(0.2, 0.2);
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(odom->snapshot().size(), 1U);

  set("count", rclcpp::ParameterValue(2));
  inject_distance(0.3, 0.3);
  EXPECT_TRUE(odom->wait_for(2));
}

// vx_cov = vel_cov * (y0^2 + y1^2) / (y1 - y0)^2, vyaw_cov = 2 * vel_cov / (y1 - y0)^2,
// with vel_cov = 0.1^2 (default vel_error): recomputed when the geometry changes.
TEST_F(WheelOdometryTest, twist_covariance_follows_the_geometry)
{
  set_valid_geometry();
  inject_distance(0.0, 0.0);
  inject_distance(0.1, 0.1);
  ASSERT_TRUE(odom->wait_for(1));
  {
    const auto & cov = odom->snapshot().back().twist.covariance;
    EXPECT_NEAR(cov[0], 0.01 * 0.08 / 0.16, 1e-9);    // vx
    EXPECT_NEAR(cov[35], 0.01 * 2.0 / 0.16, 1e-9);    // vyaw
  }

  set("wheel1.y", rclcpp::ParameterValue(0.4));     // separation 0.6 m
  inject_distance(0.2, 0.2);
  ASSERT_TRUE(odom->wait_for(2));
  {
    const auto & cov = odom->snapshot().back().twist.covariance;
    EXPECT_NEAR(cov[0], 0.01 * 0.20 / 0.36, 1e-9);
    EXPECT_NEAR(cov[35], 0.01 * 2.0 / 0.36, 1e-9);
  }
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
