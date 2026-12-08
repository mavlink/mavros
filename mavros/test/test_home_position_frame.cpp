//
// mavros
// Copyright 2026 Xia Chao, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <vector>

#include "test_plugin_helpers.hpp"
#include "../src/plugins/home_position.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;
using mavlink::common::msg::HOME_POSITION;
using mavlink::common::msg::SET_HOME_POSITION;

class HomePositionFrameTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::std_plugins::HomePositionPlugin> plugin;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::shared_ptr<TopicCapture<mavros_msgs::msg::HomePosition>> home;
  std::shared_ptr<CaptureBuffer> out;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);
    uas->set_map_frame_id("home_map");

    plugin = std::make_shared<mavros::std_plugins::HomePositionPlugin>(uas.get());
    register_plugin(uas, plugin);

    home = mavros::uas::capture_topic<mavros_msgs::msg::HomePosition>(
      plugin->get_node(), "~/home", subs, rclcpp::QoS(10));
    out = capture_sink(uas);

    add_node(uas);
    add_node(plugin->get_node());
    start_spin();

    auto all_subs = subs;
    all_subs.insert(all_subs.end(), sink_subs_.begin(), sink_subs_.end());
    ASSERT_TRUE(mavros::uas::wait_connected(all_subs));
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

  static HOME_POSITION home_position()
  {
    HOME_POSITION h{};
    h.time_usec = 1000000;
    h.latitude = 470000000;
    h.longitude = 80000000;
    h.altitude = 500000;
    h.x = 1;
    h.y = 2;
    h.z = 3;
    h.q = {1.0f, 0.0f, 0.0f, 0.0f};
    h.approach_x = 1;
    h.approach_y = 0;
    h.approach_z = 0;
    return h;
  }
};

// The local position, orientation and approach are converted NED -> ENU, so
// the header must name the map frame they are expressed in.
TEST_F(HomePositionFrameTest, home_header_uses_map_frame)
{
  inject(home_position());

  ASSERT_TRUE(home->wait_for(1)) << "no ~/home received";
  const auto msg = home->snapshot().back();
  EXPECT_EQ(msg.header.frame_id, "home_map");
}

// SET_HOME_POSITION.altitude is MSL in millimeters, while GeoPoint.altitude
// is WGS84 ellipsoid height in meters.
TEST_F(HomePositionFrameTest, set_home_altitude_is_msl_millimeters)
{
  mavros_msgs::msg::HomePosition req;
  req.header.stamp = rclcpp::Time(1, 0);
  req.geo.latitude = 47.0;
  req.geo.longitude = 8.0;
  req.geo.altitude = 500.0;
  req.position.z = 1.0;
  req.orientation.w = 1.0;

  auto pub = plugin->get_node()->create_publisher<mavros_msgs::msg::HomePosition>("~/set", 10);
  ASSERT_TRUE(mavros::uas::wait_matched(pub));
  pub->publish(req);

  auto rmsg = TestUAS::wait_msgid(*out, SET_HOME_POSITION::MSG_ID);
  ASSERT_EQ(rmsg.msgid, SET_HOME_POSITION::MSG_ID);

  auto m = TestUAS::to_mavlink(rmsg);
  SET_HOME_POSITION sent {};
  mavlink::MsgMap map(m);
  sent.deserialize(map);

  const double geoid = uas->data.ellipsoid_to_geoid_height(req.geo);
  ASSERT_LT(geoid, -1.0);
  EXPECT_EQ(sent.altitude, static_cast<int32_t>(std::lround((req.geo.altitude + geoid) * 1e3)));
  // At 47N 8E the geoid is about 48 m above the ellipsoid, so MSL must be
  // tens of meters lower; a millimeter-only shift would mean the units regressed.
  EXPECT_LT(sent.altitude, static_cast<int32_t>((req.geo.altitude - 10.0) * 1e3));
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
