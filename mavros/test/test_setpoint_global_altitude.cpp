//
// mavros
// Copyright 2026 Xia Chao, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

#include <gtest/gtest.h>

#include <chrono>
#include <limits>
#include <memory>
#include <thread>

#include "test_plugin_helpers.hpp"
#include "../src/plugins/setpoint_position.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::UAS;
using mavlink::common::msg::SET_POSITION_TARGET_GLOBAL_INT;
using mavlink::common::msg::SET_POSITION_TARGET_LOCAL_NED;

class SetpointGlobalAltitudeTest : public TestUAS
{
public:
  UAS::SharedPtr uas;
  std::shared_ptr<mavros::std_plugins::SetpointPositionPlugin> plugin;
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<CaptureBuffer> out;

  void SetUp() override
  {
    uas = create_uas();
    plugin = std::make_shared<mavros::std_plugins::SetpointPositionPlugin>(uas.get());
    register_plugin(uas, plugin);
    node = plugin->get_node();

    out = capture_sink(uas);

    add_node(uas);
    add_node(node);
    start_spin();

    ASSERT_TRUE(mavros::uas::wait_connected(sink_subs_));
  }

  void TearDown() override
  {
    stop_spin();
  }

  static SET_POSITION_TARGET_GLOBAL_INT decode(const mavros_msgs::msg::Mavlink & rmsg)
  {
    auto m = TestUAS::to_mavlink(rmsg);
    SET_POSITION_TARGET_GLOBAL_INT sent {};
    mavlink::MsgMap map(m);
    sent.deserialize(map);
    return sent;
  }
};

// GeoPoint.altitude is WGS84 above the ellipsoid, SET_POSITION_TARGET_GLOBAL_INT
// takes meters above mean sea level.
TEST_F(SetpointGlobalAltitudeTest, global_altitude_is_sent_as_msl)
{
  geographic_msgs::msg::GeoPoseStamped req;
  req.header.stamp = rclcpp::Time(1, 0);
  req.pose.position.latitude = 47.0;
  req.pose.position.longitude = 8.0;
  req.pose.position.altitude = 500.0;
  req.pose.orientation.w = 1.0;

  auto pub = node->create_publisher<geographic_msgs::msg::GeoPoseStamped>("~/global", 10);
  ASSERT_TRUE(mavros::uas::wait_matched(pub));

  // A single sample can be dropped on a busy runner, republish until captured.
  mavros_msgs::msg::Mavlink rmsg;
  for (int attempt = 0; attempt < 20 && rmsg.msgid == 0; ++attempt) {
    pub->publish(req);
    rmsg = TestUAS::wait_msgid(
      *out, SET_POSITION_TARGET_GLOBAL_INT::MSG_ID, std::chrono::milliseconds(100));
  }
  ASSERT_EQ(rmsg.msgid, SET_POSITION_TARGET_GLOBAL_INT::MSG_ID);
  const auto sent = decode(rmsg);

  const double geoid = uas->data.ellipsoid_to_geoid_height(req.pose.position);
  ASSERT_LT(geoid, -1.0);
  EXPECT_NEAR(sent.alt, req.pose.position.altitude + geoid, 1e-3);
  // The geoid is about 48 m above the ellipsoid at 47N 8E, so a target that
  // only differs by millimeters means the datum conversion is missing.
  EXPECT_LT(sent.alt, req.pose.position.altitude - 10.0);
}

class SetpointGlobalToLocalTest : public SetpointGlobalAltitudeTest
{
public:
  rclcpp::Publisher<geographic_msgs::msg::GeoPoseStamped>::SharedPtr g2l_pub;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_pub;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr local_pub;

  void SetUp() override
  {
    SetpointGlobalAltitudeTest::SetUp();

    g2l_pub = node->create_publisher<geographic_msgs::msg::GeoPoseStamped>(
      "~/global_to_local", 10);
    gps_pub = node->create_publisher<sensor_msgs::msg::NavSatFix>("global_position/global", 10);
    local_pub = node->create_publisher<geometry_msgs::msg::PoseStamped>(
      "local_position/pose", 10);

    ASSERT_TRUE(mavros::uas::wait_matched(g2l_pub));
    ASSERT_TRUE(mavros::uas::wait_matched(gps_pub));
    ASSERT_TRUE(mavros::uas::wait_matched(local_pub));
  }

  static geographic_msgs::msg::GeoPoseStamped target(double lat, double lon, double alt)
  {
    geographic_msgs::msg::GeoPoseStamped req;
    req.header.stamp = rclcpp::Time(1, 0);
    req.pose.position.latitude = lat;
    req.pose.position.longitude = lon;
    req.pose.position.altitude = alt;
    req.pose.orientation.w = 1.0;
    return req;
  }

  static sensor_msgs::msg::NavSatFix fix(double lat, double lon, double alt)
  {
    sensor_msgs::msg::NavSatFix msg;
    msg.latitude = lat;
    msg.longitude = lon;
    msg.altitude = alt;
    return msg;
  }

  static geometry_msgs::msg::PoseStamped local(double x, double y, double z)
  {
    geometry_msgs::msg::PoseStamped msg;
    msg.pose.position.x = x;
    msg.pose.position.y = y;
    msg.pose.position.z = z;
    msg.pose.orientation.w = 1.0;
    return msg;
  }

  //! Publish the target several times, return true if a setpoint was sent.
  bool target_is_sent(const geographic_msgs::msg::GeoPoseStamped & req)
  {
    for (int attempt = 0; attempt < 5; ++attempt) {
      g2l_pub->publish(req);
      auto rmsg = TestUAS::wait_msgid(
        *out, SET_POSITION_TARGET_LOCAL_NED::MSG_ID, std::chrono::milliseconds(100));
      if (rmsg.msgid == SET_POSITION_TARGET_LOCAL_NED::MSG_ID) {
        return true;
      }
    }
    return false;
  }
};

// The conversion needs the current global and local position. Before both are
// known the members used to be uninitialised and a setpoint was sent anyway.
TEST_F(SetpointGlobalToLocalTest, not_sent_without_position_state)
{
  EXPECT_FALSE(target_is_sent(target(47.0, 8.0, 510.0)));

  // A GPS fix alone is not enough, the local position is still unknown.
  gps_pub->publish(fix(47.0, 8.0, 500.0));
  EXPECT_FALSE(target_is_sent(target(47.0, 8.0, 510.0)));
}

TEST_F(SetpointGlobalToLocalTest, not_sent_for_non_finite_state_or_target)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();

  // The order of the two state messages is not guaranteed, so repeat the pair.
  for (int i = 0; i < 5; ++i) {
    local_pub->publish(local(10.0, 20.0, 30.0));
    gps_pub->publish(fix(nan, 8.0, 500.0));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_FALSE(target_is_sent(target(47.0, 8.0, 510.0)));

  for (int i = 0; i < 5; ++i) {
    local_pub->publish(local(10.0, 20.0, 30.0));
    gps_pub->publish(fix(47.0, 8.0, 500.0));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_FALSE(target_is_sent(target(nan, 8.0, 510.0)));
}

TEST_F(SetpointGlobalToLocalTest, offset_is_applied_to_local_position)
{
  // 10 m above the current position and roughly 11.1 m to the north of it.
  const auto req = target(47.0001, 8.0, 510.0);

  mavros_msgs::msg::Mavlink rmsg;
  for (int attempt = 0; attempt < 20 && rmsg.msgid == 0; ++attempt) {
    local_pub->publish(local(10.0, 20.0, 30.0));
    gps_pub->publish(fix(47.0, 8.0, 500.0));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    g2l_pub->publish(req);
    rmsg = TestUAS::wait_msgid(
      *out, SET_POSITION_TARGET_LOCAL_NED::MSG_ID, std::chrono::milliseconds(100));
  }
  ASSERT_EQ(rmsg.msgid, SET_POSITION_TARGET_LOCAL_NED::MSG_ID);

  auto m = TestUAS::to_mavlink(rmsg);
  SET_POSITION_TARGET_LOCAL_NED sent {};
  mavlink::MsgMap map(m);
  sent.deserialize(map);

  // local ENU (10, 20, 30) + ENU offset (0, ~11.1, 10), sent as NED.
  EXPECT_NEAR(sent.x, 20.0 + 11.1, 0.1);
  EXPECT_NEAR(sent.y, 10.0, 0.01);
  EXPECT_NEAR(sent.z, -40.0, 0.01);
}

// The position pair must be recent: after the state stops updating (GPS lost,
// global_position not running) targets are refused instead of using old data.
TEST_F(SetpointGlobalToLocalTest, not_sent_when_position_state_is_stale)
{
  const auto req = target(47.0, 8.0, 510.0);
  const auto count_sent = [this]() {
      size_t n = 0;
      for (const auto & m : out->snapshot()) {
        n += m.msgid == SET_POSITION_TARGET_LOCAL_NED::MSG_ID;
      }
      return n;
    };

  for (int attempt = 0; attempt < 20 && count_sent() == 0; ++attempt) {
    local_pub->publish(local(10.0, 20.0, 30.0));
    gps_pub->publish(fix(47.0, 8.0, 500.0));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    g2l_pub->publish(req);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  ASSERT_GT(count_sent(), 0u);

  // Longer than the plugin's state timeout (2 s).
  std::this_thread::sleep_for(std::chrono::milliseconds(2300));
  const auto before = count_sent();

  for (int i = 0; i < 5; ++i) {
    g2l_pub->publish(req);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  EXPECT_EQ(count_sent(), before);
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
