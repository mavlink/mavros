// Copyright 2026 The mavros Authors, All rights reserved.
// Licensed under the terms in the top-level LICENSE.md of the mavros repository.

#include <gtest/gtest.h>

#include <memory>
#include <vector>

#include "test_plugin_helpers.hpp"
#include "../src/plugins/wind_estimation.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;
using mavlink::ardupilotmega::msg::WIND;
using mavlink::common::msg::WIND_COV;

class WindEstimationCovarianceTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::std_plugins::WindEstimationPlugin> wind;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::shared_ptr<TopicCapture<geometry_msgs::msg::TwistWithCovarianceStamped>> out;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);
    uas->set_map_frame_id("wind_map");

    wind = std::make_shared<mavros::std_plugins::WindEstimationPlugin>(uas.get());
    register_plugin(uas, wind);

    out = mavros::uas::capture_topic<geometry_msgs::msg::TwistWithCovarianceStamped>(
      wind->get_node(), "wind_estimation", subs, rclcpp::SensorDataQoS());

    add_node(uas);
    add_node(wind->get_node());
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

  static WIND apm_wind()
  {
    WIND w{};
    w.direction = 90;
    w.speed = 5.0F;
    w.speed_z = 1.0F;
    return w;
  }

  static WIND_COV px4_wind()
  {
    WIND_COV w{};
    w.wind_x = 1.0F;
    w.wind_y = 2.0F;
    w.wind_z = 3.0F;
    w.var_horiz = 4.0F;
    w.var_vert = 9.0F;
    return w;
  }
};

TEST_F(WindEstimationCovarianceTest, apm_unknown_covariance_is_all_zero)
{
  inject(apm_wind());

  ASSERT_TRUE(out->wait_for(1)) << "no ~/wind_estimation received";
  const auto msg = out->snapshot().back();
  EXPECT_EQ(msg.header.frame_id, "wind_map");
  for (const double value : msg.twist.covariance) {
    EXPECT_EQ(value, 0.0);
  }
}

TEST_F(WindEstimationCovarianceTest, px4_known_covariance_is_preserved)
{
  inject(px4_wind());

  ASSERT_TRUE(out->wait_for(1)) << "no ~/wind_estimation received";
  const auto msg = out->snapshot().back();
  EXPECT_EQ(msg.header.frame_id, "wind_map");
  EXPECT_EQ(msg.twist.covariance[0], 4.0);
  EXPECT_EQ(msg.twist.covariance[2 * 6 + 2], 9.0);
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
