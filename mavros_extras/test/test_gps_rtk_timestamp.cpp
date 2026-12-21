//
// mavros
// Copyright 2026 Xia Chao, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * RTK timestamp tests for the gps_rtk and gps_status plugins:
 * - gps_rtk publishes GPS_RTK on ~/rtk_baseline;
 * - gps_status publishes GPS_RTK and GPS2_RTK on ~/gps1/rtk and ~/gps2/rtk;
 * - the header stamp follows the message time_last_baseline_ms field (ms).
 */

#include <chrono>
#include <cstdint>
#include <memory>
#include <vector>

#include "test_extras_plugin_helpers.hpp"
#include "../src/plugins/gps_rtk.cpp"  // NOLINT(build/include)
#include "../src/plugins/gps_status.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;
using mavros_msgs::msg::GPSRTK;
using mavlink::common::msg::GPS_RTK;
using mavlink::common::msg::GPS2_RTK;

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

class GpsStatusRtkTimestampTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::shared_ptr<TopicCapture<GPSRTK>> gps1;
  std::shared_ptr<TopicCapture<GPSRTK>> gps2;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);
    uas->set_timesync_mode(mavros::utils::timesync_mode::PASSTHROUGH);

    auto plugin = std::make_shared<mavros::extra_plugins::GpsStatusPlugin>(uas.get());
    register_plugin(uas, plugin);
    auto node = plugin->get_node();
    gps1 = mavros::uas::capture_topic<GPSRTK>(node, "~/gps1/rtk", subs);
    gps2 = mavros::uas::capture_topic<GPSRTK>(node, "~/gps2/rtk", subs);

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
};

TEST_F(GpsStatusRtkTimestampTest, gps1_stamp_uses_baseline_milliseconds)
{
  GPS_RTK rtk{};
  rtk.time_last_baseline_ms = 60000;
  rtk.baseline_a_mm = 1234;
  inject(rtk);

  ASSERT_TRUE(gps1->wait_for(1));
  const auto msg = gps1->snapshot().front();
  EXPECT_EQ(msg.header.stamp.sec, 60);
  EXPECT_EQ(msg.header.stamp.nanosec, 0u);
  EXPECT_EQ(msg.baseline_a, rtk.baseline_a_mm);
}

TEST_F(GpsStatusRtkTimestampTest, gps2_stamp_uses_baseline_milliseconds)
{
  GPS2_RTK rtk{};
  rtk.time_last_baseline_ms = 60000;
  rtk.baseline_a_mm = -5678;
  inject(rtk);

  ASSERT_TRUE(gps2->wait_for(1));
  const auto msg = gps2->snapshot().front();
  EXPECT_EQ(msg.header.stamp.sec, 60);
  EXPECT_EQ(msg.header.stamp.nanosec, 0u);
  EXPECT_EQ(msg.baseline_a, rtk.baseline_a_mm);
}

TEST_F(GpsStatusRtkTimestampTest, stamp_does_not_wrap_at_uint32_microsecond_limit)
{
  GPS_RTK rtk{};
  rtk.time_last_baseline_ms = 4294968;  // First millisecond beyond UINT32_MAX microseconds.
  rtk.baseline_a_mm = 9012;
  inject(rtk);

  ASSERT_TRUE(gps1->wait_for(1));
  const auto msg = gps1->snapshot().front();
  EXPECT_EQ(msg.header.stamp.sec, 4294);
  EXPECT_EQ(msg.header.stamp.nanosec, 968000000u);
  EXPECT_EQ(msg.baseline_a, rtk.baseline_a_mm);
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
