// Copyright 2026 The mavros Authors, All rights reserved.
// Licensed under the terms in the top-level LICENSE.md of the mavros repository.

#include <gtest/gtest.h>

#include <memory>
#include <vector>

#include "test_plugin_helpers.hpp"
#include "../src/plugins/global_position.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;
using mavlink::common::msg::GPS_RAW_INT;
using mavlink::standard::msg::GLOBAL_POSITION_INT;

class GlobalPositionCovarianceTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::std_plugins::GlobalPositionPlugin> global_position;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::shared_ptr<TopicCapture<nav_msgs::msg::Odometry>> local;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);

    global_position = std::make_shared<mavros::std_plugins::GlobalPositionPlugin>(uas.get());
    register_plugin(uas, global_position);

    local = mavros::uas::capture_topic<nav_msgs::msg::Odometry>(
      global_position->get_node(), "~/local", subs, rclcpp::SensorDataQoS());

    add_node(uas);
    add_node(global_position->get_node());
    start_spin();

    ASSERT_TRUE(mavros::uas::wait_connected(subs));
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

  static GPS_RAW_INT raw_gps()
  {
    GPS_RAW_INT g{};
    g.time_usec = 1000000;
    g.fix_type = 3;
    g.lat = 470000000;
    g.lon = 80000000;
    g.alt = 500000;
    g.eph = 100;
    g.epv = 100;
    g.vel = 0;
    g.cog = 0;
    g.satellites_visible = 10;
    return g;
  }

  static GLOBAL_POSITION_INT global_position_msg()
  {
    GLOBAL_POSITION_INT g{};
    g.time_boot_ms = 1000;
    g.lat = 470000000;
    g.lon = 80000000;
    g.alt = 500000;
    g.relative_alt = 500000;
    g.vx = 100;
    g.vy = 0;
    g.vz = 0;
    g.hdg = 0;
    return g;
  }
};

TEST_F(GlobalPositionCovarianceTest, local_twist_unknown_covariance_is_all_zero)
{
  inject(raw_gps());
  inject(global_position_msg());

  ASSERT_TRUE(local->wait_for(1)) << "no ~/local odometry received";
  const auto odom = local->snapshot().back();
  for (const double value : odom.twist.covariance) {
    EXPECT_EQ(value, 0.0);
  }
}

TEST_F(GlobalPositionCovarianceTest, local_pose_covariance_is_non_negative)
{
  inject(raw_gps());
  inject(global_position_msg());

  ASSERT_TRUE(local->wait_for(1)) << "no ~/local odometry received";
  const auto odom = local->snapshot().back();
  EXPECT_GE(odom.pose.covariance[0], 0.0);
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
