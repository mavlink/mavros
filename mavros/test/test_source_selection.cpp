//
// mavros
// Copyright 2026 The mavros Authors, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * Tests that the imu and rc_io plugins drop the less preferred of two MAVLink
 * messages with the same data, also when the INFO log level is disabled.
 */

#include <gtest/gtest.h>

#include <memory>
#include <vector>

#include "test_plugin_helpers.hpp"
#include "../src/plugins/imu.cpp"    // NOLINT(build/include)
#include "../src/plugins/rc_io.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;

class SourceSelectionTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::std_plugins::IMUPlugin> imu;
  std::shared_ptr<mavros::std_plugins::RCIOPlugin> rc_io;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::shared_ptr<TopicCapture<sensor_msgs::msg::Imu>> imu_data;
  std::shared_ptr<TopicCapture<sensor_msgs::msg::Imu>> imu_data_raw;
  std::shared_ptr<TopicCapture<mavros_msgs::msg::RCIn>> rc_in;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);

    imu = std::make_shared<mavros::std_plugins::IMUPlugin>(uas.get());
    rc_io = std::make_shared<mavros::std_plugins::RCIOPlugin>(uas.get());
    imu->get_logger().set_level(rclcpp::Logger::Level::Warn);
    rc_io->get_logger().set_level(rclcpp::Logger::Level::Warn);
    register_plugin(uas, imu);
    register_plugin(uas, rc_io);

    imu_data = mavros::uas::capture_topic<sensor_msgs::msg::Imu>(
      imu->get_node(), "~/data", subs, rclcpp::SensorDataQoS());
    imu_data_raw = mavros::uas::capture_topic<sensor_msgs::msg::Imu>(
      imu->get_node(), "~/data_raw", subs, rclcpp::SensorDataQoS());
    rc_in = mavros::uas::capture_topic<mavros_msgs::msg::RCIn>(rc_io->get_node(), "~/in", subs);

    add_node(uas);
    add_node(imu->get_node());
    add_node(rc_io->get_node());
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

// In each test the second published message must come from the third injected one.
TEST_F(SourceSelectionTest, attitude_is_dropped_after_attitude_quaternion)
{
  mavlink::common::msg::ATTITUDE_QUATERNION att_q{};
  att_q.q1 = 1.0f;
  att_q.rollspeed = 1.0f;
  inject(att_q);

  mavlink::common::msg::ATTITUDE att{};
  att.rollspeed = 2.0f;
  inject(att);

  att_q.rollspeed = 3.0f;
  inject(att_q);

  ASSERT_TRUE(imu_data->wait_for(2));
  EXPECT_FLOAT_EQ(imu_data->snapshot()[1].angular_velocity.x, 3.0f);
}

TEST_F(SourceSelectionTest, raw_imu_is_dropped_after_highres_imu)
{
  mavlink::common::msg::HIGHRES_IMU imu_hr{};
  imu_hr.fields_updated = 0x3f;  // accelerometer and gyroscope
  imu_hr.xgyro = 1.0f;
  inject(imu_hr);

  mavlink::common::msg::RAW_IMU imu_raw{};
  imu_raw.xgyro = 2000;
  inject(imu_raw);

  imu_hr.xgyro = 3.0f;
  inject(imu_hr);

  ASSERT_TRUE(imu_data_raw->wait_for(2));
  EXPECT_FLOAT_EQ(imu_data_raw->snapshot()[1].angular_velocity.x, 3.0f);
}

TEST_F(SourceSelectionTest, raw_imu_is_dropped_after_scaled_imu)
{
  mavlink::common::msg::SCALED_IMU imu_scaled{};
  imu_scaled.xgyro = 1000;
  inject(imu_scaled);

  mavlink::common::msg::RAW_IMU imu_raw{};
  imu_raw.xgyro = 2000;
  inject(imu_raw);

  imu_scaled.xgyro = 3000;
  inject(imu_scaled);

  ASSERT_TRUE(imu_data_raw->wait_for(2));
  EXPECT_FLOAT_EQ(imu_data_raw->snapshot()[1].angular_velocity.x, 3.0f);
}

TEST_F(SourceSelectionTest, rc_channels_raw_is_dropped_after_rc_channels)
{
  mavlink::common::msg::RC_CHANNELS channels{};
  channels.chancount = 8;
  channels.chan1_raw = 1100;
  inject(channels);

  mavlink::common::msg::RC_CHANNELS_RAW channels_raw{};
  channels_raw.chan1_raw = 1200;
  inject(channels_raw);

  channels.chan1_raw = 1300;
  inject(channels);

  ASSERT_TRUE(rc_in->wait_for(2));
  EXPECT_EQ(rc_in->snapshot()[1].channels.at(0), 1300);
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
