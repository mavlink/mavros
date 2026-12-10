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

#include <string>
#include <utility>

#include "../src/plugins/sys_status.cpp"  // NOLINT(build/include)

using mavros::std_plugins::BatteryStatusDiag;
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

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
