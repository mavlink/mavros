//
// mavros
// Copyright 2026 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * Tests for sys_status diagnostic tasks.
 */

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <utility>

#include "test_plugin_helpers.hpp"
#include "../src/plugins/sys_status.cpp"  // NOLINT(build/include)

using mavros::std_plugins::BatteryStatusDiag;
using mavros::uas::TestUAS;
using mavros::utils::enum_value;

static std::string run_value(BatteryStatusDiag & d, const std::string & key)
{
  diagnostic_updater::DiagnosticStatusWrapper stat;
  d.run(stat);
  for (const auto & kv : stat.values) {
    if (kv.key == key) {
      return kv.value;
    }
  }
  return {};
}

TEST(BatteryStatusDiag, move_construct_keeps_name_and_state)
{
  BatteryStatusDiag a("Battery 2");
  a.set(12.5f, 1.5f, 0.5f);

  BatteryStatusDiag b(std::move(a));
  EXPECT_EQ(b.getName(), "Battery 2");
  EXPECT_EQ(run_value(b, "Voltage"), "12.50");
}

TEST(BatteryStatusDiag, move_assign_copies_state)
{
  BatteryStatusDiag a("Battery");
  BatteryStatusDiag b("Battery 1");
  a.set(11.1f, 2.0f, 0.25f);
  a.setcell_v({3.7f, 3.7f, 3.7f});

  b = std::move(a);
  EXPECT_EQ(b.getName(), "Battery 1");
  EXPECT_EQ(run_value(b, "Voltage"), "11.10");
  EXPECT_EQ(run_value(b, "Cell 3"), "3.70");
}

using mavros::std_plugins::SystemStatusDiag;
using STS = mavlink::common::MAV_SYS_STATUS_SENSOR;
using STSE = mavlink::common::MAV_SYS_STATUS_SENSOR_EXTENDED;

static void run_sys(
  const mavlink::common::msg::SYS_STATUS & st, diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  SystemStatusDiag d("System");
  auto copy = st;
  d.set(copy);
  d.run(stat);
}

static std::string value_of(
  const diagnostic_updater::DiagnosticStatusWrapper & stat, const std::string & key)
{
  for (const auto & kv : stat.values) {
    if (kv.key == key) {
      return kv.value;
    }
  }
  return {};
}

static mavlink::common::msg::SYS_STATUS extended_leak_status(bool extension_used, bool healthy)
{
  mavlink::common::msg::SYS_STATUS st{};
  st.onboard_control_sensors_present = extension_used ? enum_value(STS::EXTENSION_USED) : 0;
  st.onboard_control_sensors_present_extended = enum_value(STSE::LEAK);
  st.onboard_control_sensors_enabled_extended = enum_value(STSE::LEAK);
  st.onboard_control_sensors_health_extended = healthy ? enum_value(STSE::LEAK) : 0;
  return st;
}

TEST(SystemStatusDiag, extended_sensor_failure_is_reported)
{
  diagnostic_updater::DiagnosticStatusWrapper stat;
  run_sys(extended_leak_status(true, false), stat);

  EXPECT_EQ(stat.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(value_of(stat, "Leak detection"), "Fail");
  EXPECT_EQ(value_of(stat, "Sensor enabled extended"), "0x00000002");
}

TEST(SystemStatusDiag, extended_sensor_healthy)
{
  diagnostic_updater::DiagnosticStatusWrapper stat;
  run_sys(extended_leak_status(true, true), stat);

  EXPECT_EQ(stat.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(value_of(stat, "Leak detection"), "Ok");
}

TEST(SystemStatusDiag, extended_fields_ignored_without_extension_flag)
{
  diagnostic_updater::DiagnosticStatusWrapper stat;
  run_sys(extended_leak_status(false, false), stat);

  EXPECT_EQ(stat.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(value_of(stat, "Leak detection"), "");
  EXPECT_EQ(value_of(stat, "Sensor enabled extended"), "");
}

//! The diagnostics for ArduPilot, which come and go with the connection.
class ApmDiagnosticsTest : public TestUAS
{
public:
  void SetUp() override
  {
    uas_ = create_uas();
    uas_->set_tgt(1, 1);
    plugin_ = std::make_shared<mavros::std_plugins::SystemStatusPlugin>(uas_.get());
    register_plugin(uas_, plugin_);
    uas_->update_heartbeat(
      enum_value(mavlink::minimal::MAV_TYPE::QUADROTOR),
      enum_value(mavlink::minimal::MAV_AUTOPILOT::ARDUPILOTMEGA), 0);
  }

  void set_disable_diag(const bool value)
  {
    const auto ret = plugin_->get_node()->set_parameter(rclcpp::Parameter("disable_diag", value));
    ASSERT_TRUE(ret.successful) << ret.reason;
  }

  void send_hwstatus()
  {
    mavlink::ardupilotmega::msg::HWSTATUS hwstatus {};
    hwstatus.Vcc = 5000;
    auto mmsg = convert_message(hwstatus);
    mmsg.sysid = 1;
    mmsg.compid = 1;
    route(uas_, &mmsg, mavconn::Framing::ok);
  }

  //! Take a diagnostic out of the updater, false if it is not there.
  bool take(const std::string & name)
  {
    return uas_->diagnostic_updater.removeByName(name);
  }

  mavros::uas::UAS::SharedPtr uas_;
  std::shared_ptr<mavros::std_plugins::SystemStatusPlugin> plugin_;
};

TEST_F(ApmDiagnosticsTest, memory_is_reported_by_default)
{
  uas_->update_connection_status(true);
  EXPECT_TRUE(take("APM Memory"));
  EXPECT_FALSE(take("APM Hardware"));
}

TEST_F(ApmDiagnosticsTest, hardware_is_reported_once_with_hwstatus)
{
  uas_->update_connection_status(true);
  send_hwstatus();
  send_hwstatus();
  EXPECT_TRUE(take("APM Hardware"));
  EXPECT_FALSE(take("APM Hardware"));
}

TEST_F(ApmDiagnosticsTest, both_are_removed_on_disconnect)
{
  uas_->update_connection_status(true);
  send_hwstatus();
  uas_->update_connection_status(false);
  EXPECT_FALSE(take("APM Memory"));
  EXPECT_FALSE(take("APM Hardware"));

  uas_->update_connection_status(true);
  send_hwstatus();
  EXPECT_TRUE(take("APM Memory"));
  EXPECT_TRUE(take("APM Hardware"));
}

TEST_F(ApmDiagnosticsTest, nothing_is_reported_when_disabled)
{
  set_disable_diag(true);
  uas_->update_connection_status(true);
  send_hwstatus();
  EXPECT_FALSE(take("APM Memory"));
  EXPECT_FALSE(take("APM Hardware"));

  // Switched while connected.
  set_disable_diag(false);
  send_hwstatus();
  set_disable_diag(true);
  EXPECT_FALSE(take("APM Hardware"));
  set_disable_diag(false);
  send_hwstatus();
  EXPECT_TRUE(take("APM Hardware"));
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
