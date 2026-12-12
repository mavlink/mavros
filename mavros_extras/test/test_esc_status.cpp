//
// mavros
// Copyright 2026 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include "test_extras_plugin_helpers.hpp"
#include "../src/plugins/esc_status.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;
using mavlink::common::msg::ESC_INFO;

class ESCStatusTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::extra_plugins::ESCStatusPlugin> plugin;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::shared_ptr<TopicCapture<mavros_msgs::msg::ESCInfo>> info;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);

    plugin = std::make_shared<mavros::extra_plugins::ESCStatusPlugin>(uas.get());
    register_plugin(uas, plugin);

    auto node = plugin->get_node();
    info = mavros::uas::capture_topic<mavros_msgs::msg::ESCInfo>(
      node, "~/info", subs, rclcpp::QoS(10));

    add_node(uas);
    add_node(node);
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
};

// ESC_INFO.temperature is in cdegC, the topic is in degC.
TEST_F(ESCStatusTest, info_temperature_is_in_deg_c)
{
  ESC_INFO m{};
  m.index = 0;
  m.count = 4;
  m.temperature = {2500, -1050, 0, INT16_MAX};
  inject(m);

  ASSERT_TRUE(info->wait_for(1));
  const auto msgs = info->snapshot();
  const auto & msg = msgs.back();

  ASSERT_EQ(msg.esc_info.size(), 4u);
  EXPECT_FLOAT_EQ(msg.esc_info[0].temperature, 25.0F);
  EXPECT_FLOAT_EQ(msg.esc_info[1].temperature, -10.5F);
  EXPECT_FLOAT_EQ(msg.esc_info[2].temperature, 0.0F);
  // INT16_MAX: the ESC does not supply a temperature
  EXPECT_TRUE(std::isnan(msg.esc_info[3].temperature));
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
