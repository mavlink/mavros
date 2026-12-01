//
// mavros
// Copyright 2026 Vishwa (vishwagw), All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * Tests for the vision_speed plugin: a velocity in ENU from ~/speed_twist_cov,
 * ~/speed_twist or ~/speed_vector is sent as VISION_SPEED_ESTIMATE in NED, with
 * the linear velocity covariance rotated to NED.
 */

#include <array>
#include <memory>
#include <string>
#include <vector>

#include "test_extras_plugin_helpers.hpp"
#include "../src/plugins/vision_speed_estimate.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::UAS;
using mavlink::common::msg::VISION_SPEED_ESTIMATE;

class VisionSpeedTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::extra_plugins::VisionSpeedEstimatePlugin> plugin;
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<CaptureBuffer> out;
  std::vector<rclcpp::PublisherBase::SharedPtr> pubs;   //!< kept alive until delivery

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);

    plugin = std::make_shared<mavros::extra_plugins::VisionSpeedEstimatePlugin>(uas.get());
    register_plugin(uas, plugin);
    node = plugin->get_node();

    out = capture_sink(uas);

    add_node(uas);
    add_node(node);
    start_spin();

    ASSERT_TRUE(mavros::uas::wait_connected(sink_subs_));
  }

  void TearDown() override
  {
    stop_spin();
  }

  //! Publish @a msg on @a topic of the plugin node once it is matched.
  template<class Msg>
  void publish(const std::string & topic, const Msg & msg)
  {
    auto pub = node->create_publisher<Msg>(topic, 10);
    pubs.push_back(pub);
    ASSERT_TRUE(mavros::uas::wait_matched(pub));
    pub->publish(msg);
  }

  static builtin_interfaces::msg::Time stamp(int32_t sec, uint32_t nanosec)
  {
    builtin_interfaces::msg::Time t;
    t.sec = sec;
    t.nanosec = nanosec;
    return t;
  }

  //! Velocity ENU (1, 2, 3) is NED (2, 1, -3).
  static void expect_ned_velocity(const VISION_SPEED_ESTIMATE & vs)
  {
    EXPECT_NEAR(vs.x, 2.0, 1e-6);
    EXPECT_NEAR(vs.y, 1.0, 1e-6);
    EXPECT_NEAR(vs.z, -3.0, 1e-6);
  }
};

// The linear block of the 6x6 covariance is reflected to NED (x <-> y, z sign);
// the angular block is not sent.
TEST_F(VisionSpeedTest, twist_with_covariance_is_sent_in_ned)
{
  geometry_msgs::msg::TwistWithCovarianceStamped tc;
  tc.header.stamp = stamp(10, 250000000);
  tc.twist.twist.linear.x = 1.0;
  tc.twist.twist.linear.y = 2.0;
  tc.twist.twist.linear.z = 3.0;
  tc.twist.twist.angular.z = 9.0;
  tc.twist.covariance[0 * 6 + 0] = 0.1;   // vx
  tc.twist.covariance[1 * 6 + 1] = 0.2;   // vy
  tc.twist.covariance[2 * 6 + 2] = 0.3;   // vz
  tc.twist.covariance[0 * 6 + 2] = 0.05;  // vx/vz
  tc.twist.covariance[2 * 6 + 0] = 0.05;
  tc.twist.covariance[5 * 6 + 5] = 7.0;   // angular, not sent
  publish("~/speed_twist_cov", tc);

  const auto sent = mavros::uas::wait_sent<VISION_SPEED_ESTIMATE>(*out, 1);
  ASSERT_EQ(sent.size(), 1U);
  const auto & vs = sent.front();
  EXPECT_EQ(vs.usec, 10250000U);
  expect_ned_velocity(vs);

  // Row-major 3x3, NED: ENU x/z (0.05) becomes NED y/z with the sign flipped.
  const std::array<float, 9> expected = {
    0.2f, 0.0f, 0.0f,
    0.0f, 0.1f, -0.05f,
    0.0f, -0.05f, 0.3f,
  };
  for (size_t i = 0; i < expected.size(); ++i) {
    EXPECT_NEAR(vs.covariance[i], expected[i], 1e-6) << "index " << i;
  }
}

TEST_F(VisionSpeedTest, twist_is_sent_in_ned_with_zero_covariance)
{
  geometry_msgs::msg::TwistStamped t;
  t.header.stamp = stamp(11, 0);
  t.twist.linear.x = 1.0;
  t.twist.linear.y = 2.0;
  t.twist.linear.z = 3.0;
  publish("~/speed_twist", t);

  const auto sent = mavros::uas::wait_sent<VISION_SPEED_ESTIMATE>(*out, 1);
  ASSERT_EQ(sent.size(), 1U);
  EXPECT_EQ(sent.front().usec, 11000000U);
  expect_ned_velocity(sent.front());
  for (const float c : sent.front().covariance) {
    EXPECT_FLOAT_EQ(c, 0.0f);
  }
}

TEST_F(VisionSpeedTest, vector_is_sent_in_ned_with_zero_covariance)
{
  geometry_msgs::msg::Vector3Stamped v;
  v.header.stamp = stamp(12, 500000000);
  v.vector.x = 1.0;
  v.vector.y = 2.0;
  v.vector.z = 3.0;
  publish("~/speed_vector", v);

  const auto sent = mavros::uas::wait_sent<VISION_SPEED_ESTIMATE>(*out, 1);
  ASSERT_EQ(sent.size(), 1U);
  EXPECT_EQ(sent.front().usec, 12500000U);
  expect_ned_velocity(sent.front());
  for (const float c : sent.front().covariance) {
    EXPECT_FLOAT_EQ(c, 0.0f);
  }
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
