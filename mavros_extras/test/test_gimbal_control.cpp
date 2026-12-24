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
#include <thread>
#include <vector>

#include "test_extras_plugin_helpers.hpp"
#include "../src/plugins/gimbal_control.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros_msgs::msg::GimbalManagerSetPitchyaw;
using mavlink::common::msg::GIMBAL_MANAGER_SET_MANUAL_CONTROL;
using mavlink::common::msg::GIMBAL_MANAGER_SET_PITCHYAW;

class GimbalControlTest : public TestUAS
{
public:
  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(1, 1);
    plugin = std::make_shared<mavros::extra_plugins::GimbalControlPlugin>(uas.get());
    register_plugin(uas, plugin);
    node = plugin->get_node();
    out = capture_sink(uas);
    add_node(uas);
    add_node(node);
    start_spin();
    ASSERT_TRUE(mavros::uas::wait_connected(sink_subs_));
  }

  GimbalManagerSetPitchyaw command() const
  {
    GimbalManagerSetPitchyaw msg;
    msg.target_system = 1;
    msg.target_component = 1;
    msg.flags = 4;
    msg.gimbal_device_id = 1;
    msg.pitch = 0.5F;
    msg.yaw = -0.25F;
    msg.pitch_rate = 0.75F;
    msg.yaw_rate = -0.5F;
    return msg;
  }

  std::vector<mavros_msgs::msg::Mavlink> wait_one(const size_t count = 1) const
  {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    auto buf = out->snapshot();
    while (buf.size() < count && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      buf = out->snapshot();
    }
    return buf;
  }

  mavros::uas::UAS::SharedPtr uas;
  std::shared_ptr<mavros::extra_plugins::GimbalControlPlugin> plugin;
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<CaptureBuffer> out;
};

TEST_F(GimbalControlTest, manual_control_uses_manual_control_message)
{
  auto pub = node->create_publisher<GimbalManagerSetPitchyaw>(
    "~/manager/set_manual_control", rclcpp::QoS(10));
  ASSERT_TRUE(mavros::uas::wait_matched(pub));

  pub->publish(command());
  const auto buf = wait_one();
  ASSERT_EQ(buf.size(), 1U);
  EXPECT_EQ(buf.front().msgid, GIMBAL_MANAGER_SET_MANUAL_CONTROL::MSG_ID)
    << "actual msgid=" << buf.front().msgid;
  if (buf.front().msgid != GIMBAL_MANAGER_SET_MANUAL_CONTROL::MSG_ID) {
    return;
  }

  auto mmsg = to_mavlink(buf.front());
  mavlink::MsgMap map(mmsg);
  GIMBAL_MANAGER_SET_MANUAL_CONTROL sent{};
  sent.deserialize(map);
  EXPECT_EQ(sent.target_system, 1U);
  EXPECT_EQ(sent.target_component, 1U);
  EXPECT_EQ(sent.flags, 4U);
  EXPECT_EQ(sent.gimbal_device_id, 1U);
  EXPECT_FLOAT_EQ(sent.pitch, 0.5F);
  EXPECT_FLOAT_EQ(sent.yaw, -0.25F);
  EXPECT_FLOAT_EQ(sent.pitch_rate, 0.75F);
  EXPECT_FLOAT_EQ(sent.yaw_rate, -0.5F);
}

// Control: regular pitch/yaw commands must keep using GIMBAL_MANAGER_SET_PITCHYAW.
TEST_F(GimbalControlTest, pitchyaw_uses_pitchyaw_message)
{
  auto pub = node->create_publisher<GimbalManagerSetPitchyaw>(
    "~/manager/set_pitchyaw", rclcpp::QoS(10));
  ASSERT_TRUE(mavros::uas::wait_matched(pub));

  pub->publish(command());
  const auto buf = wait_one();
  ASSERT_EQ(buf.size(), 1U);
  ASSERT_EQ(buf.front().msgid, GIMBAL_MANAGER_SET_PITCHYAW::MSG_ID);

  auto mmsg = to_mavlink(buf.front());
  mavlink::MsgMap map(mmsg);
  GIMBAL_MANAGER_SET_PITCHYAW sent{};
  sent.deserialize(map);
  EXPECT_EQ(sent.target_system, 1U);
  EXPECT_EQ(sent.target_component, 1U);
  EXPECT_EQ(sent.flags, 4U);
  EXPECT_EQ(sent.gimbal_device_id, 1U);
  EXPECT_FLOAT_EQ(sent.pitch, 0.5F);
  EXPECT_FLOAT_EQ(sent.yaw, -0.25F);
  EXPECT_FLOAT_EQ(sent.pitch_rate, 0.75F);
  EXPECT_FLOAT_EQ(sent.yaw_rate, -0.5F);
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
