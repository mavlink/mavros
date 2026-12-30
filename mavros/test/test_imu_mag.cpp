//
// mavros
// Copyright 2026 The mavros Authors, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * Tests the magnetic field topics of the imu plugin: unit, axes and time stamp,
 * and that SCALED_IMU2 / SCALED_IMU3 only publish their compass.
 */

#include <gtest/gtest.h>

#include <memory>
#include <type_traits>
#include <vector>

#include "test_plugin_helpers.hpp"
#include "../src/plugins/imu.cpp"  // NOLINT(build/include)

using mavlink::common::msg::HIGHRES_IMU;
using mavlink::common::msg::RAW_IMU;
using mavlink::common::msg::SCALED_IMU;
using mavlink::common::msg::SCALED_IMU2;
using mavlink::common::msg::SCALED_IMU3;
using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;
using sensor_msgs::msg::Imu;
using sensor_msgs::msg::MagneticField;

class ImuMagTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;
  static constexpr int64_t TIME_OFFSET_NS = 5000000000;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::std_plugins::IMUPlugin> imu;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::shared_ptr<TopicCapture<Imu>> data_raw;
  std::shared_ptr<TopicCapture<MagneticField>> mag, mag2, mag3;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);
    uas->set_time_offset(TIME_OFFSET_NS);
    imu = std::make_shared<mavros::std_plugins::IMUPlugin>(uas.get());
    register_plugin(uas, imu);

    const auto qos = rclcpp::SensorDataQoS();
    data_raw = mavros::uas::capture_topic<Imu>(imu->get_node(), "~/data_raw", subs, qos);
    mag = mavros::uas::capture_topic<MagneticField>(imu->get_node(), "~/mag", subs, qos);
    mag2 = mavros::uas::capture_topic<MagneticField>(imu->get_node(), "~/mag2", subs, qos);
    mag3 = mavros::uas::capture_topic<MagneticField>(imu->get_node(), "~/mag3", subs, qos);

    add_node(uas);
    add_node(imu->get_node());
    start_spin();

    ASSERT_TRUE(mavros::uas::wait_connected(subs));
  }

  void TearDown() override
  {
    stop_spin();
  }

  //! Inject a message with the given field [mG], in the aircraft frame.
  template<class Msg>
  void inject(int16_t x, int16_t y, int16_t z)
  {
    Msg m{};
    if constexpr (std::is_same_v<Msg, RAW_IMU>) {
      m.time_usec = 12345000;
    } else {
      m.time_boot_ms = 12345;
    }
    m.xmag = x;
    m.ymag = y;
    m.zmag = z;
    inject(m);
  }

  void inject(const mavlink::Message & m)
  {
    auto mmsg = convert_message(m);
    mmsg.sysid = FCU_SYSTEM;
    mmsg.compid = FCU_COMPONENT;
    route(uas, &mmsg, mavconn::Framing::ok);
  }

  //! Expect one message with the given field [T], in the base_link frame.
  static void expect_one(
    const TopicCapture<MagneticField> & capture, double x, double y, double z)
  {
    ASSERT_TRUE(capture.wait_for(1));
    ASSERT_EQ(capture.size(), 1u);
    const auto m = capture.snapshot()[0];
    EXPECT_NEAR(m.magnetic_field.x, x, 1e-12);
    EXPECT_NEAR(m.magnetic_field.y, y, 1e-12);
    EXPECT_NEAR(m.magnetic_field.z, z, 1e-12);
    EXPECT_EQ(m.header.frame_id, "base_link");
    EXPECT_EQ(rclcpp::Time(m.header.stamp).nanoseconds(), 12345000000 + TIME_OFFSET_NS);
  }
};

TEST_F(ImuMagTest, raw_imu_is_in_tesla)
{
  inject<RAW_IMU>(100, 20, 400);
  expect_one(*mag, 100e-7, -20e-7, -400e-7);
}

TEST_F(ImuMagTest, scaled_imu_is_in_tesla)
{
  inject<SCALED_IMU>(100, 20, 400);
  expect_one(*mag, 100e-7, -20e-7, -400e-7);
}

TEST_F(ImuMagTest, highres_imu_is_in_tesla)
{
  HIGHRES_IMU m{};
  m.time_usec = 12345000;
  m.fields_updated = 7 << 6;  // magnetometer
  m.xmag = 0.1f;
  m.ymag = 0.02f;
  m.zmag = 0.4f;
  inject(m);
  expect_one(*mag, 100e-7, -20e-7, -400e-7);
}

TEST_F(ImuMagTest, secondary_imus_publish_only_their_compass)
{
  inject<SCALED_IMU2>(-110, 30, 410);
  inject<SCALED_IMU3>(120, -40, 420);
  expect_one(*mag2, -110e-7, -30e-7, -410e-7);
  expect_one(*mag3, 120e-7, 40e-7, -420e-7);

  // The first message of the other topics must come from SCALED_IMU.
  inject<SCALED_IMU>(100, 20, 400);
  expect_one(*mag, 100e-7, -20e-7, -400e-7);
  ASSERT_TRUE(data_raw->wait_for(1));
  EXPECT_EQ(data_raw->size(), 1u);
}

TEST_F(ImuMagTest, secondary_imu_without_compass_is_skipped)
{
  inject<SCALED_IMU2>(0, 0, 0);
  inject<SCALED_IMU3>(0, 0, 0);
  inject<SCALED_IMU2>(-110, 30, 410);
  inject<SCALED_IMU3>(120, -40, 420);
  expect_one(*mag2, -110e-7, -30e-7, -410e-7);
  expect_one(*mag3, 120e-7, 40e-7, -420e-7);
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
