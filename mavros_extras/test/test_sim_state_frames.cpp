//
// mavros
// Copyright 2026 Xia Chao, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

#include "test_extras_plugin_helpers.hpp"
#include "../src/plugins/sim_state.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;
using mavlink::common::msg::SIM_STATE;

class SimStateFramesTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::extra_plugins::SimStatePlugin> plugin;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::shared_ptr<TopicCapture<sensor_msgs::msg::Imu>> attitude;
  std::shared_ptr<TopicCapture<geometry_msgs::msg::Vector3Stamped>> acceleration;
  std::shared_ptr<TopicCapture<geometry_msgs::msg::TwistStamped>> velocity_body;
  std::shared_ptr<TopicCapture<geometry_msgs::msg::TwistStamped>> velocity_local;
  std::shared_ptr<TopicCapture<sensor_msgs::msg::NavSatFix>> global_position;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);
    uas->set_base_link_frame_id("sim_body");
    uas->set_map_frame_id("sim_map");

    plugin = std::make_shared<mavros::extra_plugins::SimStatePlugin>(uas.get());
    register_plugin(uas, plugin);

    auto node = plugin->get_node();
    attitude = mavros::uas::capture_topic<sensor_msgs::msg::Imu>(
      node, "~/attitude", subs, rclcpp::QoS(10));
    acceleration = mavros::uas::capture_topic<geometry_msgs::msg::Vector3Stamped>(
      node, "~/acceleration", subs, rclcpp::QoS(10));
    velocity_body = mavros::uas::capture_topic<geometry_msgs::msg::TwistStamped>(
      node, "~/velocity_body", subs, rclcpp::QoS(10));
    velocity_local = mavros::uas::capture_topic<geometry_msgs::msg::TwistStamped>(
      node, "~/velocity_local", subs, rclcpp::QoS(10));
    global_position = mavros::uas::capture_topic<sensor_msgs::msg::NavSatFix>(
      node, "~/global_position", subs, rclcpp::QoS(10));

    add_node(uas);
    add_node(node);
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

  static SIM_STATE sim_state_with(
    double lat, double lon, int32_t lat_int, int32_t lon_int)
  {
    SIM_STATE s = sim_state();
    s.lat = static_cast<float>(lat);
    s.lon = static_cast<float>(lon);
    s.lat_int = lat_int;
    s.lon_int = lon_int;
    return s;
  }

  static SIM_STATE sim_state()
  {
    SIM_STATE s{};
    s.q1 = 1.0F;
    s.xacc = 1.0F;
    s.yacc = 2.0F;
    s.zacc = 3.0F;
    s.xgyro = 0.1F;
    s.ygyro = 0.2F;
    s.zgyro = 0.3F;
    s.lat = 47.0F;
    s.lon = 8.0F;
    s.alt = 500.0F;
    s.vn = 1.0F;
    s.ve = 2.0F;
    s.vd = 3.0F;
    s.std_dev_horz = 0.5F;
    s.std_dev_vert = 0.8F;
    return s;
  }
};

// The published frames follow the UAS frame parameters, not fixed names.
TEST_F(SimStateFramesTest, topics_use_configured_uas_frames)
{
  inject(sim_state());

  ASSERT_TRUE(attitude->wait_for(1));
  ASSERT_TRUE(acceleration->wait_for(1));
  ASSERT_TRUE(velocity_body->wait_for(1));
  ASSERT_TRUE(velocity_local->wait_for(1));
  ASSERT_TRUE(global_position->wait_for(1));

  EXPECT_EQ(attitude->snapshot().back().header.frame_id, "sim_body");
  EXPECT_EQ(acceleration->snapshot().back().header.frame_id, "sim_body");
  EXPECT_EQ(velocity_body->snapshot().back().header.frame_id, "sim_body");
  EXPECT_EQ(velocity_local->snapshot().back().header.frame_id, "sim_map");
  EXPECT_EQ(global_position->snapshot().back().header.frame_id, "sim_body");
  EXPECT_EQ(
    global_position->snapshot().back().status.status,
    sensor_msgs::msg::NavSatStatus::STATUS_FIX);
  EXPECT_EQ(
    global_position->snapshot().back().status.service,
    sensor_msgs::msg::NavSatStatus::SERVICE_GPS);

  // SIM_STATE acceleration is body-frame (FRD) and must be rotated to base_link (FLU).
  const auto accel = acceleration->snapshot().back().vector;
  EXPECT_DOUBLE_EQ(accel.x, 1.0);
  EXPECT_DOUBLE_EQ(accel.y, -2.0);
  EXPECT_DOUBLE_EQ(accel.z, -3.0);
}

TEST_F(SimStateFramesTest, global_position_uses_each_int_field)
{
  // MAVLink specifies the int fields independently: 0 means use the float.
  inject(sim_state_with(1.0, 2.0, 0, 300000000));
  ASSERT_TRUE(global_position->wait_for(1));
  auto fix = global_position->snapshot().back();
  EXPECT_DOUBLE_EQ(fix.latitude, 1.0);
  EXPECT_DOUBLE_EQ(fix.longitude, 30.0);

  inject(sim_state_with(1.0, 2.0, 100000000, 0));
  ASSERT_TRUE(global_position->wait_for(2));
  fix = global_position->snapshot().back();
  EXPECT_DOUBLE_EQ(fix.latitude, 10.0);
  EXPECT_DOUBLE_EQ(fix.longitude, 2.0);

  inject(sim_state_with(1.0, 2.0, 100000000, 200000000));
  ASSERT_TRUE(global_position->wait_for(3));
  fix = global_position->snapshot().back();
  EXPECT_DOUBLE_EQ(fix.latitude, 10.0);
  EXPECT_DOUBLE_EQ(fix.longitude, 20.0);
}

TEST_F(SimStateFramesTest, global_position_uses_floats_when_ints_are_zero)
{
  inject(sim_state_with(47.0, 8.0, 0, 0));
  ASSERT_TRUE(global_position->wait_for(1));
  const auto fix = global_position->snapshot().back();
  EXPECT_EQ(fix.status.status, sensor_msgs::msg::NavSatStatus::STATUS_FIX);
  EXPECT_EQ(fix.status.service, sensor_msgs::msg::NavSatStatus::SERVICE_GPS);
  EXPECT_DOUBLE_EQ(fix.latitude, 47.0);
  EXPECT_DOUBLE_EQ(fix.longitude, 8.0);
  EXPECT_EQ(
    fix.position_covariance_type,
    sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN);
}

TEST_F(SimStateFramesTest, global_position_without_position_reports_no_fix)
{
  inject(sim_state_with(0.0, 0.0, 0, 0));
  ASSERT_TRUE(global_position->wait_for(1));
  auto fix = global_position->snapshot().back();
  EXPECT_EQ(fix.status.status, sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX);
  EXPECT_EQ(fix.status.service, 0);
  EXPECT_EQ(
    fix.position_covariance_type,
    sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN);
  EXPECT_DOUBLE_EQ(fix.latitude, 0.0);
  EXPECT_DOUBLE_EQ(fix.longitude, 0.0);

  // NaN in a field that is actually used must not be reported as a valid fix.
  const float nan = std::numeric_limits<float>::quiet_NaN();
  inject(sim_state_with(static_cast<double>(nan), 8.0, 0, 0));
  ASSERT_TRUE(global_position->wait_for(2));
  fix = global_position->snapshot().back();
  EXPECT_EQ(fix.status.status, sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX);
  EXPECT_EQ(
    fix.position_covariance_type,
    sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN);

  // NaN longitude is also a missing position.
  inject(sim_state_with(47.0, static_cast<double>(nan), 0, 0));
  ASSERT_TRUE(global_position->wait_for(3));
  fix = global_position->snapshot().back();
  EXPECT_EQ(fix.status.status, sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX);
  EXPECT_EQ(
    fix.position_covariance_type,
    sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN);

  // A NaN float that is ignored because its int field is set does not matter.
  inject(sim_state_with(static_cast<double>(nan), 8.0, 100000000, 0));
  ASSERT_TRUE(global_position->wait_for(4));
  fix = global_position->snapshot().back();
  EXPECT_EQ(fix.status.status, sensor_msgs::msg::NavSatStatus::STATUS_FIX);
  EXPECT_DOUBLE_EQ(fix.latitude, 10.0);
  EXPECT_EQ(
    fix.position_covariance_type,
    sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN);

  // NaN altitude keeps the lat/lon fix but cannot support a known covariance.
  auto no_altitude = sim_state_with(47.0, 8.0, 0, 0);
  no_altitude.alt = nan;
  inject(no_altitude);
  ASSERT_TRUE(global_position->wait_for(5));
  fix = global_position->snapshot().back();
  EXPECT_EQ(fix.status.status, sensor_msgs::msg::NavSatStatus::STATUS_FIX);
  EXPECT_EQ(
    fix.position_covariance_type,
    sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN);
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
