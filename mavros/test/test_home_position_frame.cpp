//
// mavros
// Copyright 2026 Xia Chao, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

#include <gtest/gtest.h>

#include <memory>
#include <vector>

#include "test_plugin_helpers.hpp"
#include "../src/plugins/home_position.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;
using mavlink::common::msg::HOME_POSITION;

class HomePositionFrameTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::std_plugins::HomePositionPlugin> plugin;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::shared_ptr<TopicCapture<mavros_msgs::msg::HomePosition>> home;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);
    uas->set_map_frame_id("home_map");

    plugin = std::make_shared<mavros::std_plugins::HomePositionPlugin>(uas.get());
    register_plugin(uas, plugin);

    home = mavros::uas::capture_topic<mavros_msgs::msg::HomePosition>(
      plugin->get_node(), "~/home", subs, rclcpp::QoS(10));

    add_node(uas);
    add_node(plugin->get_node());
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

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
