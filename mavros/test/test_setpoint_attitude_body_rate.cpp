//
// mavros
// Copyright 2026 Xia Chao, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * Tests for the body rates sent by setpoint_attitude from ~/cmd_vel.
 */

#include <gtest/gtest.h>

#include <chrono>
#include <memory>

#include "test_plugin_helpers.hpp"
#include "../src/plugins/setpoint_attitude.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::UAS;
using mavlink::common::msg::SET_ATTITUDE_TARGET;

class SetpointAttitudeBodyRateTest : public TestUAS
{
public:
  UAS::SharedPtr uas;
  std::shared_ptr<mavros::std_plugins::SetpointAttitudePlugin> plugin;
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<CaptureBuffer> out;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub;
  rclcpp::Publisher<mavros_msgs::msg::Thrust>::SharedPtr thrust_pub;

  void SetUp() override
  {
    uas = create_uas();
    plugin = std::make_shared<mavros::std_plugins::SetpointAttitudePlugin>(uas.get());
    register_plugin(uas, plugin);
    node = plugin->get_node();

    out = capture_sink(uas);

    add_node(uas);
    add_node(node);
    start_spin();

    ASSERT_TRUE(mavros::uas::wait_connected(sink_subs_));

    cmd_vel_pub = node->create_publisher<geometry_msgs::msg::TwistStamped>("~/cmd_vel", 10);
    thrust_pub = node->create_publisher<mavros_msgs::msg::Thrust>("~/thrust", 10);
    ASSERT_TRUE(mavros::uas::wait_matched(cmd_vel_pub));
    ASSERT_TRUE(mavros::uas::wait_matched(thrust_pub));
  }

  void TearDown() override
  {
    stop_spin();
  }

  static SET_ATTITUDE_TARGET decode(const mavros_msgs::msg::Mavlink & rmsg)
  {
    auto m = TestUAS::to_mavlink(rmsg);
    SET_ATTITUDE_TARGET sent {};
    mavlink::MsgMap map(m);
    sent.deserialize(map);
    return sent;
  }

  //! Publish a body rate command and return the sent SET_ATTITUDE_TARGET.
  bool send_body_rate(double roll, double pitch, double yaw, SET_ATTITUDE_TARGET & sent)
  {
    for (int attempt = 0; attempt < 20; ++attempt) {
      const auto stamp = node->now();

      geometry_msgs::msg::TwistStamped cmd;
      cmd.header.stamp = stamp;
      cmd.twist.angular.x = roll;
      cmd.twist.angular.y = pitch;
      cmd.twist.angular.z = yaw;

      mavros_msgs::msg::Thrust thrust;
      thrust.header.stamp = stamp;
      thrust.thrust = 0.5f;

      cmd_vel_pub->publish(cmd);
      thrust_pub->publish(thrust);

      const auto rmsg = TestUAS::wait_msgid(
        *out, SET_ATTITUDE_TARGET::MSG_ID, std::chrono::milliseconds(100));
      if (rmsg.msgid == SET_ATTITUDE_TARGET::MSG_ID) {
        sent = decode(rmsg);
        return true;
      }
    }
    return false;
  }
};

// A roll rate command must reach the FCU as a roll rate, not as a pitch rate.
TEST_F(SetpointAttitudeBodyRateTest, roll_rate_is_sent_as_roll)
{
  SET_ATTITUDE_TARGET sent {};
  ASSERT_TRUE(send_body_rate(1.0, 0.0, 0.0, sent));

  EXPECT_NEAR(sent.body_roll_rate, 1.0, 1e-3);
  EXPECT_NEAR(sent.body_pitch_rate, 0.0, 1e-3);
  EXPECT_NEAR(sent.body_yaw_rate, 0.0, 1e-3);
}

// A pitch rate command keeps its own axis and sign in the aircraft frame.
TEST_F(SetpointAttitudeBodyRateTest, pitch_rate_is_sent_as_pitch)
{
  SET_ATTITUDE_TARGET sent {};
  ASSERT_TRUE(send_body_rate(0.0, 1.0, 0.0, sent));

  EXPECT_NEAR(sent.body_roll_rate, 0.0, 1e-3);
  EXPECT_NEAR(sent.body_pitch_rate, -1.0, 1e-3);
  EXPECT_NEAR(sent.body_yaw_rate, 0.0, 1e-3);
}

// The yaw rate sign is already correct on both sides of the transform.
TEST_F(SetpointAttitudeBodyRateTest, yaw_rate_is_sent_as_yaw)
{
  SET_ATTITUDE_TARGET sent {};
  ASSERT_TRUE(send_body_rate(0.0, 0.0, 1.0, sent));

  EXPECT_NEAR(sent.body_roll_rate, 0.0, 1e-3);
  EXPECT_NEAR(sent.body_pitch_rate, 0.0, 1e-3);
  EXPECT_NEAR(sent.body_yaw_rate, -1.0, 1e-3);
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
