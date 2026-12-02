//
// mavros
// Copyright 2026 The mavros Authors, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

#include <gtest/gtest.h>

#include <memory>
#include <vector>

#include "test_extras_plugin_helpers.hpp"
#include "../src/plugins/rangefinder.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;
using mavlink::ardupilotmega::msg::RANGEFINDER;

class RangefinderFrameTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::extra_plugins::RangefinderPlugin> plugin;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::shared_ptr<TopicCapture<sensor_msgs::msg::Range>> out;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);

    plugin = std::make_shared<mavros::extra_plugins::RangefinderPlugin>(uas.get());
    register_plugin(uas, plugin);

    out = mavros::uas::capture_topic<sensor_msgs::msg::Range>(
      plugin->get_node(), "~/rangefinder", subs, rclcpp::QoS(10));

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

  static RANGEFINDER rangefinder()
  {
    RANGEFINDER r{};
    r.distance = 1.5F;
    return r;
  }
};

TEST_F(RangefinderFrameTest, frame_id_does_not_start_with_slash)
{
  inject(rangefinder());

  ASSERT_TRUE(out->wait_for(1)) << "no ~/rangefinder received";
  const auto msg = out->snapshot().back();
  EXPECT_EQ(msg.header.frame_id, "rangefinder");
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
