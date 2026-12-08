//
// mavros
// Copyright 2026 Vishwa (vishwagw), All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * Tests for the landing_target plugin:
 * - LANDING_TARGET from the FCU is published on ~/pose_in in ENU/base_link,
 *   with the target size on ~/lt_marker;
 * - ~/pose is sent as LANDING_TARGET in NED/aircraft, and a repeated stamp
 *   is dropped;
 * - ~/raw (listen_lt) is sent with its frame-specific conversion.
 *
 * The angle, size and target_num the plugin computes from ~/pose are not
 * checked here.
 */

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "test_extras_plugin_helpers.hpp"
#include "../src/plugins/landing_target.cpp"  // NOLINT(build/include)

using mavros::uas::TestUAS;
using mavros::uas::TopicCapture;
using mavros::uas::UAS;
using mavlink::common::MAV_FRAME;
using mavlink::common::LANDING_TARGET_TYPE;
using mavlink::common::msg::LANDING_TARGET;

class LandingTargetTest : public TestUAS
{
public:
  static constexpr uint8_t FCU_SYSTEM = 1;
  static constexpr uint8_t FCU_COMPONENT = 1;

  UAS::SharedPtr uas;
  std::shared_ptr<mavros::extra_plugins::LandingTargetPlugin> plugin;
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<CaptureBuffer> out;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  std::vector<rclcpp::PublisherBase::SharedPtr> pubs;   //!< kept alive until delivery
  std::shared_ptr<TopicCapture<geometry_msgs::msg::PoseStamped>> pose_in;
  std::shared_ptr<TopicCapture<geometry_msgs::msg::Vector3Stamped>> marker;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(FCU_SYSTEM, FCU_COMPONENT);

    plugin = std::make_shared<mavros::extra_plugins::LandingTargetPlugin>(uas.get());
    register_plugin(uas, plugin);
    node = plugin->get_node();

    pose_in = mavros::uas::capture_topic<geometry_msgs::msg::PoseStamped>(
      node, "~/pose_in", subs, rclcpp::SensorDataQoS());
    marker = mavros::uas::capture_topic<geometry_msgs::msg::Vector3Stamped>(
      node, "~/lt_marker", subs, rclcpp::SensorDataQoS());
    out = capture_sink(uas);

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

  //! Position (1, 2, 3) with identity orientation.
  static geometry_msgs::msg::Pose pose_123()
  {
    geometry_msgs::msg::Pose p;
    p.position.x = 1.0;
    p.position.y = 2.0;
    p.position.z = 3.0;
    p.orientation.w = 1.0;
    return p;
  }

  static double yaw_of(const Eigen::Quaterniond & q)
  {
    return mavros::ftf::quaternion_get_yaw(q);
  }
};

// NED (1, 2, 3) -> ENU (2, 1, -3); a level target facing North (identity in
// NED/aircraft) has yaw +90 deg in ENU/base_link.
TEST_F(LandingTargetTest, landing_target_from_the_fcu_is_published_in_enu)
{
  LANDING_TARGET lt{};
  lt.time_usec = 1000000;
  lt.target_num = 1;
  lt.frame = mavros::utils::enum_value(MAV_FRAME::LOCAL_NED);
  lt.x = 1.0f;
  lt.y = 2.0f;
  lt.z = 3.0f;
  lt.q = {1.0f, 0.0f, 0.0f, 0.0f};
  lt.position_valid = 1;
  inject(lt);

  ASSERT_TRUE(pose_in->wait_for(1));
  const auto p = pose_in->snapshot().front();
  EXPECT_EQ(p.header.frame_id, "landing_target_1");
  EXPECT_NEAR(p.pose.position.x, 2.0, 1e-6);
  EXPECT_NEAR(p.pose.position.y, 1.0, 1e-6);
  EXPECT_NEAR(p.pose.position.z, -3.0, 1e-6);

  Eigen::Quaterniond q;
  tf2::fromMsg(p.pose.orientation, q);
  EXPECT_NEAR(yaw_of(q), M_PI / 2.0, 1e-6);

  // The configured target size (target_size.x/y, default 1 m).
  ASSERT_TRUE(marker->wait_for(1));
  const auto m = marker->snapshot().front();
  EXPECT_DOUBLE_EQ(m.vector.x, 1.0);
  EXPECT_DOUBLE_EQ(m.vector.y, 1.0);
  EXPECT_DOUBLE_EQ(m.vector.z, 0.0);
}

// The pose and marker carry the configured frame_id; the TF frame is derived
// from target_num, as before this change.
TEST_F(LandingTargetTest, pose_and_marker_use_configured_frame)
{
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("frame_id", "configured_frame")).successful);

  LANDING_TARGET lt{};
  lt.time_usec = 2000000;
  lt.target_num = 2;
  lt.frame = mavros::utils::enum_value(MAV_FRAME::LOCAL_NED);
  lt.x = 1.0f;
  lt.y = 2.0f;
  lt.z = 3.0f;
  lt.q = {1.0f, 0.0f, 0.0f, 0.0f};
  lt.position_valid = 1;
  inject(lt);

  ASSERT_TRUE(pose_in->wait_for(1));
  ASSERT_TRUE(marker->wait_for(1));
  const auto p = pose_in->snapshot().front();
  const auto m = marker->snapshot().front();
  EXPECT_EQ(p.header.frame_id, "configured_frame");
  EXPECT_EQ(m.header.frame_id, "configured_frame");
  EXPECT_EQ(m.header.stamp, p.header.stamp);

  geometry_msgs::msg::TransformStamped tf;
  bool found = false;
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (std::chrono::steady_clock::now() < deadline) {
    if (uas->tf2_buffer.canTransform("landing_target_2", "camera_center", tf2::TimePointZero)) {
      tf = uas->tf2_buffer.lookupTransform(
        "landing_target_2", "camera_center", tf2::TimePointZero);
      found = true;
      break;
    }
    inject(lt);  // the /tf broadcast is volatile and may precede listener matching
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_TRUE(found) << "no landing_target_2 -> camera_center transform";
  EXPECT_EQ(tf.header.frame_id, "landing_target_2");
  EXPECT_EQ(tf.child_frame_id, "camera_center");
}

// The size message comes from the same LANDING_TARGET as the pose, so it
// must carry the same reference frame and timestamp.
TEST_F(LandingTargetTest, lt_marker_header_matches_pose)
{
  LANDING_TARGET lt{};
  lt.time_usec = 1000000;
  lt.target_num = 1;
  lt.frame = mavros::utils::enum_value(MAV_FRAME::LOCAL_NED);
  lt.x = 1.0f;
  lt.y = 2.0f;
  lt.z = 3.0f;
  lt.q = {1.0f, 0.0f, 0.0f, 0.0f};
  lt.position_valid = 1;
  inject(lt);

  ASSERT_TRUE(pose_in->wait_for(1));
  ASSERT_TRUE(marker->wait_for(1));
  const auto p = pose_in->snapshot().front();
  const auto m = marker->snapshot().front();
  EXPECT_EQ(m.header.frame_id, "landing_target_1");
  EXPECT_EQ(m.header.frame_id, p.header.frame_id);
  EXPECT_EQ(m.header.stamp, p.header.stamp);
}

// MAVLink defines position_valid=0 as an angle-only target: x, y and z are
// undefined and must not be published as a valid pose.
TEST_F(LandingTargetTest, angle_only_target_does_not_publish_pose)
{
  LANDING_TARGET lt{};
  lt.time_usec = 3000000;
  lt.target_num = 3;
  lt.frame = mavros::utils::enum_value(MAV_FRAME::LOCAL_NED);
  lt.x = 1.0f;
  lt.y = 2.0f;
  lt.z = 3.0f;
  lt.q = {1.0f, 0.0f, 0.0f, 0.0f};
  lt.position_valid = 0;
  inject(lt);

  ASSERT_TRUE(marker->wait_for(1));
  std::this_thread::sleep_for(300ms);
  EXPECT_TRUE(pose_in->snapshot().empty());
}

TEST_F(LandingTargetTest, landing_target_from_another_system_is_ignored)
{
  LANDING_TARGET lt{};
  lt.q = {1.0f, 0.0f, 0.0f, 0.0f};
  auto mmsg = convert_message(lt);
  mmsg.sysid = FCU_SYSTEM + 1;
  mmsg.compid = FCU_COMPONENT;
  route(uas, &mmsg, mavconn::Framing::ok);

  std::this_thread::sleep_for(300ms);
  EXPECT_TRUE(pose_in->snapshot().empty());
  EXPECT_TRUE(marker->snapshot().empty());
}

// ENU/base_link -> NED/aircraft; frame and type from the mav_frame and
// land_target_type parameters (LOCAL_NED, VISION_FIDUCIAL by default).
TEST_F(LandingTargetTest, pose_is_sent_as_landing_target_in_ned)
{
  geometry_msgs::msg::PoseStamped ps;
  ps.header.stamp = stamp(20, 500000000);
  ps.pose = pose_123();
  publish("~/pose", ps);

  const auto sent = mavros::uas::wait_sent<LANDING_TARGET>(*out, 1);
  ASSERT_EQ(sent.size(), 1U);
  const auto & lt = sent.front();
  EXPECT_EQ(lt.time_usec, 20500000U);
  EXPECT_EQ(lt.frame, mavros::utils::enum_value(MAV_FRAME::LOCAL_NED));
  EXPECT_EQ(lt.type, mavros::utils::enum_value(LANDING_TARGET_TYPE::VISION_FIDUCIAL));
  EXPECT_EQ(lt.position_valid, 1);
  EXPECT_NEAR(lt.x, 2.0, 1e-6);
  EXPECT_NEAR(lt.y, 1.0, 1e-6);
  EXPECT_NEAR(lt.z, -3.0, 1e-6);
  EXPECT_NEAR(lt.distance, std::sqrt(14.0), 1e-5);

  // Identity in ENU/base_link (facing East) is yaw +90 deg in NED/aircraft.
  EXPECT_NEAR(yaw_of(mavros::ftf::mavlink_to_quaternion(lt.q)), M_PI / 2.0, 1e-5);
}

TEST_F(LandingTargetTest, pose_with_a_repeated_stamp_is_dropped)
{
  auto pub = node->create_publisher<geometry_msgs::msg::PoseStamped>("~/pose", 10);
  ASSERT_TRUE(mavros::uas::wait_matched(pub));

  geometry_msgs::msg::PoseStamped ps;
  ps.header.stamp = stamp(30, 0);
  ps.pose = pose_123();
  pub->publish(ps);
  ASSERT_EQ(mavros::uas::wait_sent<LANDING_TARGET>(*out, 1).size(), 1U);

  ps.pose.position.x = 5.0;
  pub->publish(ps);
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(mavros::uas::sent_messages<LANDING_TARGET>(*out).size(), 1U);

  ps.header.stamp = stamp(30, 1000);
  pub->publish(ps);
  const auto sent = mavros::uas::wait_sent<LANDING_TARGET>(*out, 2);
  ASSERT_EQ(sent.size(), 2U);
  EXPECT_EQ(sent.back().time_usec, 30000001U);
  EXPECT_NEAR(sent.back().y, 5.0, 1e-6);   // ENU x -> NED y
}

// ~/raw is only subscribed with listen_lt. Its frame field takes MAVLink
// MAV_FRAME values; LOCAL_NED converts from ENU/base_link.
TEST_F(LandingTargetTest, raw_landing_target_in_local_ned)
{
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("listen_lt", true)).successful);

  mavros_msgs::msg::LandingTarget raw;
  raw.header.stamp = stamp(40, 0);
  raw.target_num = 7;
  raw.frame = mavros::utils::enum_value(MAV_FRAME::LOCAL_NED);
  raw.angle = {0.1f, 0.2f};
  raw.distance = 5.0f;
  raw.size = {0.3f, 0.4f};
  raw.pose = pose_123();
  raw.type = mavros::utils::enum_value(LANDING_TARGET_TYPE::VISION_OTHER);
  publish("~/raw", raw);

  const auto sent = mavros::uas::wait_sent<LANDING_TARGET>(*out, 1);
  ASSERT_EQ(sent.size(), 1U);
  const auto & lt = sent.front();
  EXPECT_EQ(lt.time_usec, 40000000U);
  EXPECT_EQ(lt.target_num, 7);
  EXPECT_EQ(lt.frame, raw.frame);
  EXPECT_EQ(lt.type, raw.type);
  EXPECT_EQ(lt.position_valid, 1);
  EXPECT_FLOAT_EQ(lt.angle_x, 0.1f);
  EXPECT_FLOAT_EQ(lt.angle_y, 0.2f);
  EXPECT_FLOAT_EQ(lt.distance, 5.0f);
  EXPECT_FLOAT_EQ(lt.size_x, 0.3f);
  EXPECT_FLOAT_EQ(lt.size_y, 0.4f);
  EXPECT_NEAR(lt.x, 2.0, 1e-6);
  EXPECT_NEAR(lt.y, 1.0, 1e-6);
  EXPECT_NEAR(lt.z, -3.0, 1e-6);
}

// BODY_FRD converts base_link (FLU) to aircraft (FRD): y and z change sign.
TEST_F(LandingTargetTest, raw_landing_target_in_body_frd)
{
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("listen_lt", true)).successful);

  mavros_msgs::msg::LandingTarget raw;
  raw.header.stamp = stamp(41, 0);
  raw.frame = mavros::utils::enum_value(MAV_FRAME::BODY_FRD);
  raw.pose = pose_123();
  publish("~/raw", raw);

  const auto sent = mavros::uas::wait_sent<LANDING_TARGET>(*out, 1);
  ASSERT_EQ(sent.size(), 1U);
  const auto & lt = sent.front();
  EXPECT_EQ(lt.position_valid, 1);
  EXPECT_NEAR(lt.x, 1.0, 1e-6);
  EXPECT_NEAR(lt.y, -2.0, 1e-6);
  EXPECT_NEAR(lt.z, -3.0, 1e-6);
}

// Other frames send no position (angle-only use) and mark it invalid.
TEST_F(LandingTargetTest, raw_landing_target_in_other_frame_has_no_position)
{
  ASSERT_TRUE(node->set_parameter(rclcpp::Parameter("listen_lt", true)).successful);

  mavros_msgs::msg::LandingTarget raw;
  raw.header.stamp = stamp(42, 0);
  raw.frame = mavros::utils::enum_value(MAV_FRAME::GLOBAL);
  raw.angle = {0.1f, 0.2f};
  raw.pose = pose_123();
  publish("~/raw", raw);

  const auto sent = mavros::uas::wait_sent<LANDING_TARGET>(*out, 1);
  ASSERT_EQ(sent.size(), 1U);
  const auto & lt = sent.front();
  EXPECT_EQ(lt.position_valid, 0);
  EXPECT_FLOAT_EQ(lt.angle_x, 0.1f);
  EXPECT_FLOAT_EQ(lt.x, 0.0f);
  EXPECT_FLOAT_EQ(lt.y, 0.0f);
  EXPECT_FLOAT_EQ(lt.z, 0.0f);
}

int main(int argc, char ** argv)
{
  TestUAS::Init();
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
