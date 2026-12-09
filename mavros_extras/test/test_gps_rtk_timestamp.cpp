//
// mavros
// Copyright 2026 Xia Chao, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * Tests for the gps_rtk plugin:
 * - GPS_RTK from the FCU is published on ~/rtk_baseline;
 * - the header stamp follows the message time_last_baseline_ms field (ms).
 */

#include <chrono>
#include <memory>
#include <vector>

#include "test_extras_plugin_helpers.hpp"
#include "../src/plugins/gps_rtk.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;
using mavlink::common::msg::GPS_RTK;

class GpsRtkTimestampTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::extra_plugins::GpsRtkPlugin> plugin;
  rclcpp::Node::SharedPtr node;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::shared_ptr<TopicCapture<mavros_msgs::msg::RTKBaseline>> baseline;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);
    uas->set_timesync_mode(mavros::utils::timesync_mode::PASSTHROUGH);

    plugin = std::make_shared<mavros::extra_plugins::GpsRtkPlugin>(uas.get());
    register_plugin(uas, plugin);
    node = plugin->get_node();

    baseline = mavros::uas::capture_topic<mavros_msgs::msg::RTKBaseline>(
      node, "~/rtk_baseline", subs, rclcpp::QoS(1));

    add_node(uas);
    add_node(node);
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
};

TEST_F(GpsRtkTimestampTest, baseline_stamp_uses_time_last_baseline_ms)
{
  GPS_RTK rtk{};
  rtk.time_last_baseline_ms = 60000;  // 60 s since boot
  inject(rtk);

  ASSERT_TRUE(baseline->wait_for(1));
  const auto msgs = baseline->snapshot();
  const auto & stamp = msgs.front().header.stamp;

  // 60000 ms is 60 s; a stamp of 60000 s means the value was scaled twice.
  EXPECT_EQ(stamp.sec, 60);
  EXPECT_EQ(stamp.nanosec, 0u);
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
