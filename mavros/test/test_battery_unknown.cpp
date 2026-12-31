//
// mavros
// Copyright 2026 Xia Chao, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * Tests for unknown battery values (issue #2407):
 * - current / percentage marked -1 by MAVLink must be published as NaN;
 * - pack voltage must be a real value: fall back to SYS_STATUS for battery 0,
 *   never a 0.0 cell total and never the 65.535 V UINT16_MAX placeholder;
 * - BatteryStatusDiag reports "No data" when the voltage is unknown.
 */

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <thread>
#include <vector>

#include "test_plugin_helpers.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "../src/plugins/sys_status.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;
using mavros::std_plugins::BatteryStatusDiag;
using BatteryMsg = sensor_msgs::msg::BatteryState;
using mavlink::common::msg::SYS_STATUS;
using mavlink::common::msg::BATTERY_STATUS;

class BatteryUnknownTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::std_plugins::SystemStatusPlugin> plugin;
  rclcpp::Node::SharedPtr node;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::shared_ptr<TopicCapture<BatteryMsg>> battery;
  std::shared_ptr<TopicCapture<mavros_msgs::msg::BatteryStatus>> battery_status_capture;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);

    plugin = std::make_shared<mavros::std_plugins::SystemStatusPlugin>(uas.get());
    register_plugin(uas, plugin);
    node = plugin->get_node();

    battery = mavros::uas::capture_topic<BatteryMsg>(
      node, "battery", subs, rclcpp::SensorDataQoS());
    battery_status_capture = mavros::uas::capture_topic<mavros_msgs::msg::BatteryStatus>(
      node, "battery_status", subs, rclcpp::SensorDataQoS());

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

  static SYS_STATUS sys_status(uint16_t voltage_mv, int16_t current_ca, int8_t remaining)
  {
    SYS_STATUS s{};
    s.voltage_battery = voltage_mv;
    s.current_battery = current_ca;
    s.battery_remaining = remaining;
    return s;
  }

  static BATTERY_STATUS battery_status(uint8_t id, int16_t current_ca, int8_t remaining)
  {
    BATTERY_STATUS b{};
    b.id = id;
    b.current_battery = current_ca;
    b.battery_remaining = remaining;
    b.voltages.fill(UINT16_MAX);   // no valid cell voltage
    return b;
  }
};

TEST_F(BatteryUnknownTest, battery_status_scales_supplemental_telemetry)
{
  auto status = battery_status(3, 525, 76);
  using BatteryStatus = mavros_msgs::msg::BatteryStatus;
  status.battery_function = BatteryStatus::FUNCTION_PROPULSION;
  status.voltages = {4100, 4101, 4102, 4103, 4104, 4105, 4106, 4107, 4108, 4109};
  status.current_consumed = 1234;
  status.energy_consumed = 2456;
  status.time_remaining = 900;
  status.charge_state = BatteryStatus::CHARGE_STATE_FAILED;
  status.mode = BatteryStatus::MODE_AUTO_DISCHARGING;
  status.fault_bitmask = BatteryStatus::FAULT_CELL_FAIL | BatteryStatus::FAULT_DEEP_DISCHARGE;

  inject(status);
  ASSERT_TRUE(battery_status_capture->wait_for(1));
  const auto received = battery_status_capture->snapshot().back();

  ASSERT_TRUE(battery->wait_for(1));
  const auto state = battery->snapshot().back();
  EXPECT_EQ(received.header.stamp, state.header.stamp);
  EXPECT_EQ(received.id, status.id);
  EXPECT_EQ(state.location, "id3");
  EXPECT_EQ(received.battery_function, status.battery_function);
  EXPECT_DOUBLE_EQ(received.charge_consumed, 1.234);
  EXPECT_DOUBLE_EQ(received.energy_consumed, 245600.0);
  EXPECT_DOUBLE_EQ(received.time_remaining, 900.0);
  EXPECT_EQ(received.charge_state, status.charge_state);
  EXPECT_EQ(received.mode, status.mode);
  EXPECT_EQ(received.fault_bitmask, status.fault_bitmask);
  EXPECT_EQ(state.power_supply_status, BatteryMsg::POWER_SUPPLY_STATUS_DISCHARGING);
  EXPECT_EQ(state.power_supply_health, BatteryMsg::POWER_SUPPLY_HEALTH_UNSPEC_FAILURE);
}

TEST_F(BatteryUnknownTest, battery_status_reports_nan_without_voltage)
{
  auto status = battery_status(1, -1, -1);
  status.current_consumed = -1;
  status.energy_consumed = -1;
  status.time_remaining = 0;

  inject(status);
  ASSERT_TRUE(battery_status_capture->wait_for(1));
  const auto received = battery_status_capture->snapshot().back();

  EXPECT_EQ(received.id, status.id);
  EXPECT_TRUE(std::isnan(received.charge_consumed));
  EXPECT_TRUE(std::isnan(received.energy_consumed));
  EXPECT_TRUE(std::isnan(received.time_remaining));
  EXPECT_FALSE(battery->wait_for(1, std::chrono::milliseconds(300)));

  status.current_consumed = 0;
  status.energy_consumed = 0;
  inject(status);
  ASSERT_TRUE(battery_status_capture->wait_for(2));
  const auto zero = battery_status_capture->snapshot().back();
  EXPECT_DOUBLE_EQ(zero.charge_consumed, 0.0);
  EXPECT_DOUBLE_EQ(zero.energy_consumed, 0.0);
}

TEST_F(BatteryUnknownTest, battery_status_maps_ros_status_and_health)
{
  using BatteryStatus = mavros_msgs::msg::BatteryStatus;
  const struct
  {
    uint8_t charge_state;
    uint32_t fault_bitmask;
    uint8_t expected_status;
    uint8_t expected_health;
  } cases[] = {
    {0, 0, BatteryMsg::POWER_SUPPLY_STATUS_DISCHARGING, BatteryMsg::POWER_SUPPLY_HEALTH_UNKNOWN},
    {BatteryStatus::CHARGE_STATE_CHARGING, 0,
      BatteryMsg::POWER_SUPPLY_STATUS_CHARGING, BatteryMsg::POWER_SUPPLY_HEALTH_UNKNOWN},
    {BatteryStatus::CHARGE_STATE_FAILED, 0,
      BatteryMsg::POWER_SUPPLY_STATUS_DISCHARGING, BatteryMsg::POWER_SUPPLY_HEALTH_UNSPEC_FAILURE},
    {BatteryStatus::CHARGE_STATE_UNHEALTHY, BatteryStatus::FAULT_UNDER_TEMPERATURE,
      BatteryMsg::POWER_SUPPLY_STATUS_DISCHARGING, BatteryMsg::POWER_SUPPLY_HEALTH_COLD},
    {BatteryStatus::CHARGE_STATE_FAILED,
      BatteryStatus::FAULT_OVER_TEMPERATURE | BatteryStatus::FAULT_UNDER_TEMPERATURE |
      BatteryStatus::FAULT_CELL_FAIL,
      BatteryMsg::POWER_SUPPLY_STATUS_DISCHARGING, BatteryMsg::POWER_SUPPLY_HEALTH_OVERHEAT},
    {BatteryStatus::CHARGE_STATE_UNHEALTHY, BatteryStatus::FAULT_OVER_CURRENT,
      BatteryMsg::POWER_SUPPLY_STATUS_DISCHARGING, BatteryMsg::POWER_SUPPLY_HEALTH_UNKNOWN},
  };

  auto status = battery_status(1, 500, 80);
  status.voltages[0] = 12000;
  size_t count = 0;
  for (const auto & test : cases) {
    SCOPED_TRACE(count);
    status.charge_state = test.charge_state;
    status.fault_bitmask = test.fault_bitmask;
    inject(status);
    ASSERT_TRUE(battery->wait_for(++count));
    const auto state = battery->snapshot().back();
    EXPECT_EQ(state.power_supply_status, test.expected_status);
    EXPECT_EQ(state.power_supply_health, test.expected_health);
  }
}

// SYS_STATUS with a real voltage but unknown current / remaining.
TEST_F(BatteryUnknownTest, sys_status_unknown_current_and_percentage_are_nan)
{
  inject(sys_status(12000, -1, -1));
  ASSERT_TRUE(battery->wait_for(1));
  const auto b = battery->snapshot().back();

  EXPECT_TRUE(std::isnan(b.current));
  EXPECT_TRUE(std::isnan(b.percentage));
  EXPECT_TRUE(std::isnan(b.temperature));
  EXPECT_FLOAT_EQ(b.voltage, 12.0f);
  EXPECT_FALSE(battery_status_capture->wait_for(1, std::chrono::milliseconds(300)));
}

TEST_F(BatteryUnknownTest, battery_temperature_is_celsius_or_nan)
{
  auto status = battery_status(0, 500, 80);
  status.voltages[0] = 12000;
  status.temperature = -525;
  inject(status);
  ASSERT_TRUE(battery->wait_for(1));
  EXPECT_FLOAT_EQ(battery->snapshot().back().temperature, -5.25f);

  status.temperature = INT16_MAX;
  inject(status);
  ASSERT_TRUE(battery->wait_for(2));
  EXPECT_TRUE(std::isnan(battery->snapshot().back().temperature));
}

// Battery 0 with no valid cell voltage falls back to the SYS_STATUS voltage.
TEST_F(BatteryUnknownTest, battery0_falls_back_to_sys_status_voltage)
{
  inject(sys_status(12000, -1, -1));
  inject(battery_status(0, -1, -1));
  ASSERT_TRUE(battery->wait_for(2));
  const auto b = battery->snapshot().back();

  EXPECT_FLOAT_EQ(b.voltage, 12.0f);
  EXPECT_TRUE(std::isnan(b.current));
  EXPECT_TRUE(std::isnan(b.percentage));
}

// Item 2: a non-main battery with valid current / percentage but no voltage is
// not published. The red run showed the dropped values: -5 A and 0.8.
TEST_F(BatteryUnknownTest, non_main_battery_without_voltage_is_not_published)
{
  inject(battery_status(1, 500, 80));   // 5 A, 80 %, no cell voltage
  EXPECT_FALSE(battery->wait_for(1, std::chrono::milliseconds(300)));
}

// Item 3: SYS_STATUS voltage_battery == UINT16_MAX is unknown, so no battery
// message with the 65.535 V placeholder is published.
TEST_F(BatteryUnknownTest, sys_status_invalid_voltage_is_not_published)
{
  inject(sys_status(UINT16_MAX, 500, 80));
  EXPECT_FALSE(battery->wait_for(1, std::chrono::milliseconds(300)));
}

// Item 4: the diagnostic reports "No data" when the voltage is unknown and does
// not print unknown current / remaining as nan.
TEST(BatteryStatusDiagUnknown, no_data_when_voltage_unknown)
{
  BatteryStatusDiag d("Battery");
  d.set(NAN, NAN, NAN);

  diagnostic_updater::DiagnosticStatusWrapper stat;
  d.run(stat);

  EXPECT_EQ(stat.message, "No data");
  bool current_unknown = false;
  for (const auto & kv : stat.values) {
    if (kv.key == "Current") {
      current_unknown = (kv.value == "unknown");
    }
  }
  EXPECT_TRUE(current_unknown);
}

// Item 5: the diagnostic "Current" keeps the same sign whether it is fed by
// SYS_STATUS or by BATTERY_STATUS (both use the published, negated current).
TEST_F(BatteryUnknownTest, diagnostic_current_sign_is_consistent)
{
  std::vector<rclcpp::SubscriptionBase::SharedPtr> diag_subs;
  auto diag = mavros::uas::capture_topic<diagnostic_msgs::msg::DiagnosticArray>(
    uas, "diagnostics", diag_subs, rclcpp::QoS(10));

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (diag_subs.front()->get_publisher_count() == 0 &&
    std::chrono::steady_clock::now() < deadline)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  auto battery_current = [&](size_t expect_count) -> std::string {
      uas->diagnostic_updater.force_update();
      if (!diag->wait_for(expect_count, std::chrono::milliseconds(1000))) {
        return {};
      }
      const auto arr = diag->snapshot().back();
      for (const auto & st : arr.status) {
        if (st.name.find("Battery") == std::string::npos) {
          continue;
        }
        for (const auto & kv : st.values) {
          if (kv.key == "Current") {
            return kv.value;
          }
        }
      }
      return {};
    };

  // Fed by SYS_STATUS only (no BATTERY_STATUS yet).
  inject(sys_status(12000, 500, 80));
  const auto from_sys = battery_current(1);

  // Fed by BATTERY_STATUS id 0 with the same physical current.
  BATTERY_STATUS b = battery_status(0, 500, 80);
  b.voltages[0] = 12000;   // one valid cell so a real voltage is published
  inject(b);
  const auto from_batt = battery_current(2);

  ASSERT_FALSE(from_sys.empty());
  ASSERT_FALSE(from_batt.empty());
  EXPECT_EQ(from_sys, from_batt);
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
