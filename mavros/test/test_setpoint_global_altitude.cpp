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
#include <memory>

#include "test_plugin_helpers.hpp"
#include "../src/plugins/setpoint_position.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::UAS;
using mavlink::common::msg::SET_POSITION_TARGET_GLOBAL_INT;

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

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
