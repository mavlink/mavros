//
// mavros
// Copyright 2027 Xia Chao, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * Tests for the distance_sensor plugin: a sensor_msgs/Range subscribed by the
 * plugin is sent as a DISTANCE_SENSOR message to the FCU.
 */

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "test_extras_plugin_helpers.hpp"
#include "../src/plugins/distance_sensor.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::UAS;
using mavlink::common::msg::DISTANCE_SENSOR;

class DistanceSensorTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::extra_plugins::DistanceSensorPlugin> plugin;
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<CaptureBuffer> out;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);

    plugin = std::make_shared<mavros::extra_plugins::DistanceSensorPlugin>(uas.get());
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

  void configure(const std::string & config)
  {
    ASSERT_TRUE(
      node->set_parameter(rclcpp::Parameter("config", config)).successful);
  }

  void publish_range(const std::string & topic, float field_of_view)
  {
    auto pub = node->create_publisher<sensor_msgs::msg::Range>(
      topic, rclcpp::SensorDataQoS());
    ASSERT_TRUE(mavros::uas::wait_matched(pub));

    sensor_msgs::msg::Range msg;
    msg.header.stamp.sec = 12;
    msg.header.stamp.nanosec = 345000000;
    msg.radiation_type = sensor_msgs::msg::Range::INFRARED;
    msg.field_of_view = field_of_view;
    msg.min_range = 0.2F;
    msg.max_range = 5.0F;
    msg.range = 1.5F;
    pub->publish(msg);
  }
};

// Shipped config entries such as laser_1_sub omit the optional FOV ratios.
// The default ratio must be 1.0 so Range.field_of_view reaches the FCU.
TEST_F(DistanceSensorTest, default_fov_ratios_preserve_range_field_of_view)
{
  configure(
    "laser_1_sub:\n"
    "  subscriber: true\n"
    "  id: 3\n"
    "  orientation: PITCH_270\n");

  publish_range("laser_1_sub", 0.5F);

  const auto sent = mavros::uas::wait_sent<DISTANCE_SENSOR>(*out, 1);
  ASSERT_EQ(sent.size(), 1U);
  const auto & m = sent.front();
  EXPECT_EQ(m.id, 3);
  EXPECT_EQ(static_cast<int>(m.orientation), 25);  // PITCH_270
  EXPECT_EQ(m.current_distance, 150);
  EXPECT_EQ(m.min_distance, 20);
  EXPECT_EQ(m.max_distance, 500);
  EXPECT_NEAR(m.horizontal_fov, 0.5F, 1e-5F);
  EXPECT_NEAR(m.vertical_fov, 0.5F, 1e-5F);
}

// Explicit ratios still scale the Range field_of_view as configured.
TEST_F(DistanceSensorTest, explicit_fov_ratios_scale_range_field_of_view)
{
  configure(
    "laser_1_sub:\n"
    "  subscriber: true\n"
    "  id: 3\n"
    "  orientation: PITCH_270\n"
    "  horizontal_fov_ratio: 0.5\n"
    "  vertical_fov_ratio: 2.0\n");

  publish_range("laser_1_sub", 0.4F);

  const auto sent = mavros::uas::wait_sent<DISTANCE_SENSOR>(*out, 1);
  ASSERT_EQ(sent.size(), 1U);
  const auto & m = sent.front();
  EXPECT_NEAR(m.horizontal_fov, 0.2F, 1e-5F);
  EXPECT_NEAR(m.vertical_fov, 0.8F, 1e-5F);
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
