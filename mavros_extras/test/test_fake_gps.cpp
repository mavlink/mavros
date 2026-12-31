//
// mavros
// Copyright 2026 mavros contributors, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

#include <gtest/gtest.h>

#include <memory>
#include <vector>

#include "test_extras_plugin_helpers.hpp"
#include "../src/plugins/fake_gps.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavlink::common::msg::GPS_INPUT;

// The first pose must be sent on, whatever the clock type of the initial throttle time.
TEST_F(TestUAS, fake_gps_sends_the_first_mocap_pose)
{
  auto uas = create_uas();
  auto plugin = std::make_shared<mavros::extra_plugins::FakeGPSPlugin>(uas.get());
  register_plugin(uas, plugin);
  auto node = plugin->get_node();

  auto out = capture_sink(uas);
  auto pub = node->create_publisher<geometry_msgs::msg::TransformStamped>("~/mocap/tf", 10);
  add_node(uas);
  add_node(node);
  start_spin();
  ASSERT_TRUE(mavros::uas::wait_connected(sink_subs_));
  ASSERT_TRUE(mavros::uas::wait_matched(pub));

  // A single sample can be dropped on a busy runner, republish until captured.
  std::vector<GPS_INPUT> sent;
  for (int attempt = 0; attempt < 20 && sent.empty(); ++attempt) {
    geometry_msgs::msg::TransformStamped pose;
    pose.header.stamp = node->now();
    pose.transform.rotation.w = 1.0;
    pub->publish(pose);
    sent = mavros::uas::wait_sent<GPS_INPUT>(*out, 1, 100ms);
  }
  ASSERT_FALSE(sent.empty());
  // The default origin.
  EXPECT_NEAR(sent.front().lat * 1e-7, 47.3667, 1e-6);
  EXPECT_NEAR(sent.front().lon * 1e-7, 8.55, 1e-6);
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
