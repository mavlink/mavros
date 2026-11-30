// Copyright 2026 The mavros Authors, All rights reserved.
// Licensed under the terms in the top-level LICENSE.md of the mavros repository.

// Wheel odometry twist is computed in the robot (child) frame. Its stamped
// message has one frame field, so that field must name the child frame.

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "test_extras_plugin_helpers.hpp"
#include "../src/plugins/wheel_odometry.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;
using mavlink::common::msg::WHEEL_DISTANCE;

class WheelOdometryTwistFrameTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::extra_plugins::WheelOdometryPlugin> plugin;
  rclcpp::Node::SharedPtr node;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::shared_ptr<TopicCapture<geometry_msgs::msg::TwistWithCovarianceStamped>> velocity;
  uint64_t time_usec = 1000000;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);

    sensor_msgs::msg::Imu imu;
    imu.orientation.z = std::sin(0.15);
    imu.orientation.w = std::cos(0.15);
    uas->data.update_attitude_imu_enu(imu);

    plugin = std::make_shared<mavros::extra_plugins::WheelOdometryPlugin>(uas.get());
    register_plugin(uas, plugin);
    node = plugin->get_node();

    velocity = mavros::uas::capture_topic<geometry_msgs::msg::TwistWithCovarianceStamped>(
      node, "~/velocity", subs);

    add_node(uas);
    add_node(node);
    start_spin();

    ASSERT_TRUE(mavros::uas::wait_connected(subs));

    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("wheel0.y", -0.2)).successful);
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("wheel1.y", 0.2)).successful);
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("frame_id", "my_odom")).successful);
    ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("child_frame_id", "my_base")).successful);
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

  void inject_distance(double left, double right)
  {
    WHEEL_DISTANCE wd{};
    time_usec += 100000;
    wd.time_usec = time_usec;
    wd.count = 2;
    wd.distance[0] = left;
    wd.distance[1] = right;
    inject(wd);
  }
};

TEST_F(WheelOdometryTwistFrameTest, velocity_header_uses_child_frame)
{
  inject_distance(0.0, 0.0);
  inject_distance(0.1, 0.1);

  ASSERT_TRUE(velocity->wait_for(1)) << "no ~/velocity received";
  const auto msg = velocity->snapshot().front();
  EXPECT_EQ(msg.header.frame_id, "my_base")
    << "twist is in the child frame, header.frame_id must name it";
}

int main(int argc, char ** argv)
{
  const char * args[] = {
    "test_wheel_odometry_twist",
    "--ros-args",
    "-p", "send_twist:=true",
  };
  rclcpp::init(4, args);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
