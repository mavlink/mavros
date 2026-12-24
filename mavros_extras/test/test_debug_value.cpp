//
// mavros
// Copyright 2026 Xia Chao, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <vector>

#include "test_extras_plugin_helpers.hpp"
#include "../src/plugins/debug_value.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;
using mavros_msgs::msg::DebugValue;
using mavlink::common::msg::DEBUG_FLOAT_ARRAY;

class DebugValueTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::extra_plugins::DebugValuePlugin> plugin;
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<CaptureBuffer> out;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::shared_ptr<TopicCapture<DebugValue>> arrays;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);

    plugin = std::make_shared<mavros::extra_plugins::DebugValuePlugin>(uas.get());
    register_plugin(uas, plugin);
    node = plugin->get_node();

    out = capture_sink(uas);
    arrays = mavros::uas::capture_topic<DebugValue>(
      node, "~/debug_float_array", subs);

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

// DEBUG_FLOAT_ARRAY uses array_id to distinguish arrays; sending it through
// ~/send must preserve a non-zero ID on the wire.
TEST_F(DebugValueTest, send_float_array_preserves_array_id)
{
  auto pub = node->create_publisher<DebugValue>("~/send", rclcpp::QoS(10));
  ASSERT_TRUE(mavros::uas::wait_matched(pub));

  DebugValue msg;
  msg.header.stamp.sec = 12;
  msg.header.stamp.nanosec = 345000000;
  msg.type = DebugValue::TYPE_DEBUG_FLOAT_ARRAY;
  msg.name = "arr";
  msg.array_id = 42;
  msg.data = {1.5F, -2.5F, 3.0F};
  pub->publish(msg);

  const auto sent = mavros::uas::wait_sent<DEBUG_FLOAT_ARRAY>(*out, 1);
  ASSERT_EQ(sent.size(), 1U);
  const auto & m = sent.front();
  EXPECT_EQ(m.array_id, 42U);
  EXPECT_EQ(mavlink::to_string(m.name), "arr");
  EXPECT_EQ(m.time_usec, 12345000U);
  EXPECT_FLOAT_EQ(m.data[0], 1.5F);
  EXPECT_FLOAT_EQ(m.data[1], -2.5F);
  EXPECT_FLOAT_EQ(m.data[2], 3.0F);
}

// Control: the same field is already preserved in the incoming direction.
TEST_F(DebugValueTest, received_float_array_preserves_array_id)
{
  DEBUG_FLOAT_ARRAY m{};
  m.time_usec = 12345000;
  mavlink::set_string(m.name, "arr");
  m.array_id = 42;
  m.data[0] = 1.5F;
  m.data[1] = -2.5F;
  m.data[2] = 3.0F;
  inject(m);

  ASSERT_TRUE(arrays->wait_for(1));
  const auto dv = arrays->snapshot().back();
  EXPECT_EQ(dv.type, DebugValue::TYPE_DEBUG_FLOAT_ARRAY);
  EXPECT_EQ(dv.array_id, 42);
  EXPECT_EQ(dv.name, "arr");
  EXPECT_FLOAT_EQ(dv.data.at(0), 1.5F);
  EXPECT_FLOAT_EQ(dv.data.at(1), -2.5F);
  EXPECT_FLOAT_EQ(dv.data.at(2), 3.0F);
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
