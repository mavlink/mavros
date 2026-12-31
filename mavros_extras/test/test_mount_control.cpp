//
// mavros
// Copyright 2026 Xia Chao, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include "test_extras_plugin_helpers.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "../src/plugins/mount_control.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros_msgs::msg::MountControl;
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using mavlink::common::msg::COMMAND_LONG;
using mavlink::common::msg::MOUNT_ORIENTATION;

TEST_F(TestUAS, mount_control_matching_angles_have_zero_error)
{
  auto uas = create_uas();
  uas->set_tgt(1, 1);
  auto plugin = std::make_shared<mavros::extra_plugins::MountControlPlugin>(uas.get());
  register_plugin(uas, plugin);
  auto node = plugin->get_node();

  // Register the task once both the command and orientation are available.
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("disable_diag", true)).successful);
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("debounce_s", 0.0)).successful);
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("err_threshold_deg", 10.0)).successful);

  auto out = capture_sink(uas);
  auto subs = sink_subs_;
  auto orientation = mavros::uas::capture_topic<geometry_msgs::msg::Quaternion>(
    node, "~/orientation", subs);
  auto command_pub = node->create_publisher<MountControl>("~/command", 10);
  add_node(uas);
  add_node(node);
  start_spin();
  ASSERT_TRUE(mavros::uas::wait_connected(subs));
  ASSERT_TRUE(mavros::uas::wait_matched(command_pub));

  MountControl command;
  command.mode = MountControl::MAV_MOUNT_MODE_MAVLINK_TARGETING;
  command.roll = 20.0f;
  command.pitch = 10.0f;
  command.yaw = 0.0f;
  command_pub->publish(command);
  ASSERT_FALSE(mavros::uas::wait_sent<COMMAND_LONG>(*out, 1).empty());

  MOUNT_ORIENTATION feedback{};
  feedback.roll = command.roll;
  feedback.pitch = command.pitch;
  feedback.yaw = command.yaw;
  feedback.yaw_absolute = command.yaw;
  auto msg = convert_message(feedback);
  msg.sysid = 1;
  msg.compid = 1;
  route(uas, &msg, mavconn::Framing::ok);
  ASSERT_TRUE(orientation->wait_for(1));

  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("disable_diag", false)).successful);
  auto diagnostics = mavros::uas::capture_topic<DiagnosticArray>(uas, "diagnostics", subs);
  ASSERT_TRUE(mavros::uas::wait_connected(subs));

  // The first update starts the debounce timer. Even a zero delay requires time to advance.
  const auto before = diagnostics->size();
  uas->diagnostic_updater.force_update();
  std::this_thread::sleep_for(20ms);
  uas->diagnostic_updater.force_update();
  ASSERT_TRUE(diagnostics->wait_for(before + 2, 1s));

  const auto latest = diagnostics->snapshot().back();
  const auto mount = std::find_if(
    latest.status.rbegin(), latest.status.rend(), [](const auto & status) {
      return status.name.find("Mount") != std::string::npos;
    });
  ASSERT_NE(mount, latest.status.rend());
  EXPECT_EQ(mount->level, DiagnosticStatus::OK);
  EXPECT_EQ(mount->message, "Normal");
  for (const auto * key : {"Roll err (deg)", "Pitch err (deg)", "Yaw err (deg)"}) {
    const auto value = std::find_if(
      mount->values.begin(), mount->values.end(), [key](const auto & kv) {return kv.key == key;});
    ASSERT_NE(value, mount->values.end()) << key;
    EXPECT_NEAR(std::stod(value->value), 0.0, 1e-3) << key;
  }
}

// Without any MOUNT_ORIENTATION the diagnostic has to report that, not throw.
TEST_F(TestUAS, mount_control_without_orientation_is_stale)
{
  auto uas = create_uas();
  uas->set_tgt(1, 1);
  auto plugin = std::make_shared<mavros::extra_plugins::MountControlPlugin>(uas.get());
  register_plugin(uas, plugin);
  auto node = plugin->get_node();

  auto diagnostics = mavros::uas::capture_topic<DiagnosticArray>(uas, "diagnostics", sink_subs_);
  auto command_pub = node->create_publisher<MountControl>("~/command", 10);
  add_node(uas);
  add_node(node);
  start_spin();
  ASSERT_TRUE(mavros::uas::wait_connected(sink_subs_));
  ASSERT_TRUE(mavros::uas::wait_matched(command_pub));

  MountControl command;
  command.mode = MountControl::MAV_MOUNT_MODE_MAVLINK_TARGETING;

  // A single sample can be dropped on a busy runner, republish until the setpoint is stored.
  auto level = DiagnosticStatus::OK;
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (level != DiagnosticStatus::STALE && std::chrono::steady_clock::now() < deadline) {
    command_pub->publish(command);
    std::this_thread::sleep_for(20ms);
    ASSERT_NO_THROW(uas->diagnostic_updater.force_update());
    const auto messages = diagnostics->snapshot();
    for (const auto & msg : messages) {
      for (const auto & status : msg.status) {
        if (status.name.find("Mount") != std::string::npos) {
          level = status.level;
        }
      }
    }
  }
  EXPECT_EQ(level, DiagnosticStatus::STALE);
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
