//
// mavros
// Copyright 2026 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <thread>
#include <vector>

#include "test_extras_plugin_helpers.hpp"
#include "../src/plugins/guided_target.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;
using mavlink::common::msg::POSITION_TARGET_GLOBAL_INT;

class GuidedTargetTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::extra_plugins::GuidedTargetPlugin> plugin;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::shared_ptr<TopicCapture<geometry_msgs::msg::PoseStamped>> goal;
  rclcpp::Publisher<geographic_msgs::msg::GeoPointStamped>::SharedPtr origin_pub;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);

    plugin = std::make_shared<mavros::extra_plugins::GuidedTargetPlugin>(uas.get());
    register_plugin(uas, plugin);

    auto node = plugin->get_node();
    goal = mavros::uas::capture_topic<geometry_msgs::msg::PoseStamped>(
      node, "/move_base_simple/goal", subs, rclcpp::QoS(10));
    origin_pub = node->create_publisher<geographic_msgs::msg::GeoPointStamped>(
      "global_position/gp_origin", mavros::LatchedStateQoS(),
      mavros::NonIntraProcessPublisherOptions());

    add_node(uas);
    add_node(node);
    start_spin();

    ASSERT_TRUE(mavros::uas::wait_connected(subs));
    ASSERT_TRUE(mavros::uas::wait_matched(origin_pub));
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

  void publish_origin(double lat, double lon, double alt)
  {
    geographic_msgs::msg::GeoPointStamped msg;
    msg.position.latitude = lat;
    msg.position.longitude = lon;
    msg.position.altitude = alt;
    origin_pub->publish(msg);
  }

  static POSITION_TARGET_GLOBAL_INT target(double lat, double lon, float alt)
  {
    POSITION_TARGET_GLOBAL_INT pt{};
    pt.time_boot_ms = 1000;
    pt.lat_int = static_cast<int32_t>(lat * 1e7);
    pt.lon_int = static_cast<int32_t>(lon * 1e7);
    pt.alt = alt;
    return pt;
  }

  //! Inject the target until a goal is published or the attempts run out.
  bool goal_is_published(const POSITION_TARGET_GLOBAL_INT & pt, int attempts = 5)
  {
    const auto before = goal->snapshot().size();
    for (int i = 0; i < attempts; ++i) {
      inject(pt);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      if (goal->snapshot().size() > before) {
        return true;
      }
    }
    return false;
  }
};

// Without a map origin there is nothing to convert against. The check used to
// only warn and then went on to publish a goal computed from a zero origin.
TEST_F(GuidedTargetTest, target_without_origin_is_not_published)
{
  EXPECT_FALSE(goal_is_published(target(47.0001, 8.0, 500.0f)));
}

// The origin topic carries latitude/longitude/altitude. It used to be stored as
// if it were ECEF meters, which put the goal millions of meters away.
TEST_F(GuidedTargetTest, target_is_published_relative_to_origin)
{
  // 0.0001 deg of latitude is about 11.1 m to the north (ENU y).
  const auto pt = target(47.0001, 8.0, 123.0f);

  bool published = false;
  for (int attempt = 0; attempt < 20 && !published; ++attempt) {
    publish_origin(47.0, 8.0, 500.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    published = goal_is_published(pt, 1);
  }
  ASSERT_TRUE(published);

  const auto msg = goal->snapshot().back();
  EXPECT_EQ(msg.header.frame_id, "map");
  EXPECT_NEAR(msg.pose.position.x, 0.0, 0.01);
  EXPECT_NEAR(msg.pose.position.y, 11.1, 0.1);
  EXPECT_DOUBLE_EQ(msg.pose.position.z, 0.0);

  // The same target is not published twice, a new one is.
  EXPECT_FALSE(goal_is_published(pt));
  EXPECT_TRUE(goal_is_published(target(47.0, 8.0001, 123.0f)));
  const auto east = goal->snapshot().back();
  EXPECT_NEAR(east.pose.position.x, 7.6, 0.1);
  EXPECT_NEAR(east.pose.position.y, 0.0, 0.01);
}

// lat_int/lon_int come from the wire and can hold values outside +-90/+-180 deg.
TEST_F(GuidedTargetTest, out_of_range_target_is_not_published)
{
  bool published = false;
  for (int attempt = 0; attempt < 20 && !published; ++attempt) {
    publish_origin(47.0, 8.0, 500.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    published = goal_is_published(target(47.0001, 8.0, 0.0f), 1);
  }
  ASSERT_TRUE(published);

  EXPECT_FALSE(goal_is_published(target(120.0, 8.0, 0.0f)));
  EXPECT_FALSE(goal_is_published(target(47.0, 200.0, 0.0f)));
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
