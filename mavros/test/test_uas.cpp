//
// mavros
// Copyright 2021 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * Test mavros uas node
 */

#include <gtest/gtest.h>
#include <gmock/gmock.h>

#include <chrono>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/executors.hpp"
#include "mavconn/interface.hpp"
#include "mavros/mavros_uas.hpp"
#include "mavros/plugin_filter.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "test_geoid_dataset.hpp"

using ::testing::_;
using ::testing::Return;

using namespace mavros;         // NOLINT
using namespace mavros::uas;    // NOLINT
using namespace mavros::plugin; // NOLINT

using namespace mavconn; // NOLINT
using mavlink_message_t = mavlink::mavlink_message_t;
using msgid_t = mavlink::msgid_t;

namespace mavlink
{
namespace common
{
using namespace mavlink::minimal;     // NOLINT
namespace msg
{
using namespace mavlink::minimal::msg;         // NOLINT
}
}
}  // namespace mavlink

class MockUAS : public UAS
{
public:
  using SharedPtr = std::shared_ptr<MockUAS>;

  explicit MockUAS(const std::string name_)
  : UAS(name_) {}

  MOCK_METHOD1(create_plugin_instance, plugin::Plugin::SharedPtr(const std::string & pl_name));
};

class MockPlugin : public plugin::Plugin
{
public:
  using SharedPtr = std::shared_ptr<MockPlugin>;

  explicit MockPlugin(UAS::SharedPtr uas_)
  : Plugin(uas_.get()) {}

  MOCK_METHOD0(get_subscriptions, plugin::Plugin::Subscriptions(void));

  inline plugin::Plugin::SharedPtr getptr()
  {
    return std::static_pointer_cast<plugin::Plugin>(shared_from_this());
  }

  inline Subscriptions allsubs()
  {
    return {
      make_handler(mavlink::common::msg::STATUSTEXT::MSG_ID, &MockPlugin::handle_statustext_raw),
      make_handler(&MockPlugin::handle_heartbeat_anyok),
      make_handler(&MockPlugin::handle_heartbeat_systemandok),
      make_handler(&MockPlugin::handle_heartbeat_componentandok)
    };
  }

  inline Subscriptions rawsubs()
  {
    return {
      make_handler(mavlink::common::msg::STATUSTEXT::MSG_ID, &MockPlugin::handle_statustext_raw),
    };
  }

  MOCK_METHOD2(handle_statustext_raw, void(const mavlink_message_t * msg, const Framing framing));
  MOCK_METHOD3(
    handle_heartbeat_anyok,
    void(const mavlink_message_t * msg, mavlink::common::msg::HEARTBEAT & hb,
    filter::AnyOk filter));
  MOCK_METHOD3(
    handle_heartbeat_systemandok,
    void(const mavlink_message_t * msg, mavlink::common::msg::HEARTBEAT & hb,
    filter::SystemAndOk filter));
  MOCK_METHOD3(
    handle_heartbeat_componentandok,
    void(const mavlink_message_t * msg, mavlink::common::msg::HEARTBEAT & hb,
    filter::ComponentAndOk filter));
};

namespace mavros
{
namespace uas
{

class TestUAS : public ::testing::Test
{
public:
  TestUAS()
  {
    // std::cout << "init" << std::endl;
    rclcpp::init(0, nullptr);
    skip_without_geoid_dataset();
  }

  ~TestUAS()
  {
    // NOTE(vooon): required to remove any remaining Nodes
    // std::cout << "kill" << std::endl;
    rclcpp::shutdown();
  }

  MockUAS::SharedPtr create_node()
  {
    auto uas = std::make_shared<MockUAS>("test_mavros_uas");
    uas->startup_delay_timer->cancel();
    return uas;
  }

  UAS::SharedPtr create_tf_node(bool static_only)
  {
    auto uas = std::make_shared<UAS>(
      // intra-process as in mavros_node (Humble rejects it for a transient_local subscription)
      rclcpp::NodeOptions()
      .use_intra_process_comms(true)
      .parameter_overrides({{"tf.static_only", static_only}}),
      "test_mavros_uas_tf");
    uas->startup_delay_timer->cancel();
    return uas;
  }

  bool has_tf_listener(UAS::SharedPtr uas)
  {
    return uas->tf2_listener != nullptr;
  }

  struct ReceivedTf
  {
    bool static_frame;
    bool dynamic_frame;
  };

  //! Publish a static map -> static_frame and a dynamic map -> dynamic_frame while spinning the
  //! UAS node, until the expected frames reached its tf2 buffer (5 s at most). Without an expected
  //! dynamic frame it keeps publishing for 1 s more, to give it the chance to arrive.
  ReceivedTf receive_transforms(UAS::SharedPtr uas, bool expect_dynamic)
  {
    using namespace std::chrono_literals;
    auto pub_node = std::make_shared<rclcpp::Node>("test_tf_publisher");
#ifdef USE_OLD_TF2_ROS
    tf2_ros::StaticTransformBroadcaster static_br(pub_node);
    tf2_ros::TransformBroadcaster br(pub_node);
#else
    tf2_ros::StaticTransformBroadcaster static_br(*pub_node);
    tf2_ros::TransformBroadcaster br(*pub_node);
#endif

    geometry_msgs::msg::TransformStamped tf;
    tf.header.frame_id = "map";
    tf.transform.rotation.w = 1.0;
    tf.child_frame_id = "static_frame";
    tf.header.stamp = pub_node->now();
    static_br.sendTransform(tf);

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(uas);
    exec.add_node(pub_node);

    ReceivedTf ret{};
    tf.child_frame_id = "dynamic_frame";
    auto deadline = std::chrono::steady_clock::now() + 5s;
    bool settling = false;
    while (std::chrono::steady_clock::now() < deadline) {
      tf.header.stamp = pub_node->now();
      br.sendTransform(tf);
      exec.spin_some();
      std::this_thread::sleep_for(10ms);

      ret.static_frame = uas->tf2_buffer.canTransform("map", "static_frame", tf2::TimePointZero);
      ret.dynamic_frame = uas->tf2_buffer.canTransform("map", "dynamic_frame", tf2::TimePointZero);
      if (!settling && ret.static_frame && (ret.dynamic_frame || !expect_dynamic)) {
        if (expect_dynamic) {
          break;
        }
        settling = true;
        deadline = std::chrono::steady_clock::now() + 1s;
      }
    }

    return ret;
  }

  template<typename TimerT>
  std::function<void()> take_callback(const std::shared_ptr<TimerT> & timer)
  {
    timer->reset();
    // Humble: call() returns bool and execute_callback() takes no arguments.
    // Newer rclcpp: call() returns the call info that execute_callback() consumes.
    // Probe the execute_callback() signature, since call() exists on both.
    if constexpr (requires(std::shared_ptr<void> data) {timer->execute_callback(data);}) {
      auto data = timer->call();
      return [timer, data]() {timer->execute_callback(data);};
    } else {
      return [timer]() {timer->execute_callback();};
    }
  }

  std::function<void()> take_startup_callback(MockUAS::SharedPtr uas)
  {
    return take_callback(uas->startup_delay_timer);
  }

  void set_lists(MockUAS::SharedPtr p, UAS::StrV denylist, UAS::StrV allowlist)
  {
    p->plugin_denylist = denylist;
    p->plugin_allowlist = allowlist;
  }

  bool is_plugin_allowed(MockUAS::SharedPtr p, const std::string pl_name)
  {
    return p->is_plugin_allowed(pl_name);
  }

  void add_plugin(MockUAS::SharedPtr p, const std::string & pl_name)
  {
    p->add_plugin(pl_name);
  }

  void plugin_route(MockUAS::SharedPtr p, const mavlink_message_t * msg, const Framing framing)
  {
    p->plugin_route(msg, framing);
  }

  void recv_message(MockUAS::SharedPtr p, mavros_msgs::msg::Mavlink::UniquePtr rmsg)
  {
    p->recv_message(std::move(rmsg));
  }

  mavlink_message_t convert_message(const mavlink::Message & msg, const uint16_t source = 0x0101)
  {
    mavlink_message_t ret{};
    mavlink::MsgMap map(ret);
    ret.sysid = source >> 8;
    ret.compid = source & 0xFF;
    msg.serialize(map);

    return ret;
  }

  mavlink::common::msg::HEARTBEAT make_heartbeat()
  {
    using mavlink::common::MAV_AUTOPILOT;
    using mavlink::common::MAV_MODE;
    using mavlink::common::MAV_STATE;
    using mavlink::common::MAV_TYPE;

    mavlink::common::msg::HEARTBEAT hb = {};
    hb.type = static_cast<int>(MAV_TYPE::ONBOARD_CONTROLLER);
    hb.autopilot = static_cast<int>(MAV_AUTOPILOT::INVALID);
    hb.base_mode = static_cast<int>(MAV_MODE::MANUAL_ARMED);
    hb.custom_mode = 0;
    hb.system_status = static_cast<int>(MAV_STATE::ACTIVE);

    return hb;
  }
};

TEST_F(TestUAS, startup_callback_after_context_shutdown)
{
  auto uas = create_node();
  // Keep the baseline path from invoking an unconfigured mock plugin factory.
  uas->set_parameter(rclcpp::Parameter("plugin_denylist", UAS::StrV{"*"}));
  auto callback = take_startup_callback(uas);
  rclcpp::shutdown();
  EXPECT_NO_THROW(callback());
}

TEST_F(TestUAS, startup_shutdown_race_does_not_escape)
{
  auto uas = create_node();
  EXPECT_CALL(*uas, create_plugin_instance(_)).WillOnce(
    ::testing::InvokeWithoutArgs([]() -> plugin::Plugin::SharedPtr {
      rclcpp::shutdown();
      throw std::runtime_error("ROS resource creation interrupted by shutdown");
    }));
  auto callback = take_startup_callback(uas);
  EXPECT_NO_THROW(callback());
}

TEST_F(TestUAS, startup_error_with_valid_context_is_not_hidden)
{
  auto uas = create_node();
  EXPECT_CALL(*uas, create_plugin_instance(_)).WillOnce(
    ::testing::InvokeWithoutArgs([]() -> plugin::Plugin::SharedPtr {
      throw std::runtime_error("invalid startup configuration");
    }));
  auto callback = take_startup_callback(uas);
  EXPECT_THROW(callback(), std::runtime_error);
  EXPECT_TRUE(rclcpp::ok());
  // Stop the context before local node destruction, even if its thread is still starting.
  rclcpp::shutdown();
}

TEST_F(TestUAS, is_plugin_allowed)
{
  auto uas = create_node();

  // by default all allowed
  set_lists(uas, {}, {});
  EXPECT_EQ(true, is_plugin_allowed(uas, "test1"));
  EXPECT_EQ(true, is_plugin_allowed(uas, "test2"));

  // check denylist
  set_lists(uas, {"test1", "prefix*", "*suffix"}, {});
  EXPECT_EQ(false, is_plugin_allowed(uas, "test1"));
  EXPECT_EQ(true, is_plugin_allowed(uas, "test2"));
  EXPECT_EQ(false, is_plugin_allowed(uas, "prefix_test"));
  EXPECT_EQ(false, is_plugin_allowed(uas, "test_suffix"));

  // check allowlist
  set_lists(uas, {"*"}, {"test1", "prefix*", "*suffix"});
  EXPECT_EQ(true, is_plugin_allowed(uas, "test1"));
  EXPECT_EQ(false, is_plugin_allowed(uas, "test2"));
  EXPECT_EQ(true, is_plugin_allowed(uas, "prefix_test"));
  EXPECT_EQ(true, is_plugin_allowed(uas, "test_suffix"));
}

TEST_F(TestUAS, add_plugin__route_message__filter)
{
  auto uas = create_node();
  auto plugin1 = std::make_shared<MockPlugin>(uas);
  auto subs1 = plugin1->allsubs();
  auto plugin2 = std::make_shared<MockPlugin>(uas);
  auto subs2 = plugin2->rawsubs();

  // XXX(vooon): silence leak warnings: they work badly with shared_ptr
  testing::Mock::AllowLeak(&(*uas));
  testing::Mock::AllowLeak(&(*plugin1));
  testing::Mock::AllowLeak(&(*plugin2));

  mavlink::common::msg::STATUSTEXT stxt{};
  auto m_stxt = convert_message(stxt, 0x0000);

  auto hb = make_heartbeat();
  auto m_hb11 = convert_message(hb, 0x0101);
  auto m_hb12 = convert_message(hb, 0x0102);
  auto m_hb21 = convert_message(hb, 0x0201);

  EXPECT_CALL(*uas, create_plugin_instance("test1")).WillRepeatedly(Return(plugin1));
  EXPECT_CALL(*uas, create_plugin_instance("test2")).WillRepeatedly(Return(plugin2));
  EXPECT_CALL(*plugin1, get_subscriptions()).WillRepeatedly(Return(subs1));
  EXPECT_CALL(*plugin2, get_subscriptions()).WillRepeatedly(Return(subs2));

  add_plugin(uas, "test1");
  add_plugin(uas, "test2");

  EXPECT_CALL(*plugin1, handle_statustext_raw).Times(2);
  EXPECT_CALL(*plugin2, handle_statustext_raw).Times(2);
  EXPECT_CALL(*plugin1, handle_heartbeat_anyok).Times(3);
  EXPECT_CALL(*plugin1, handle_heartbeat_systemandok).Times(2);
  EXPECT_CALL(*plugin1, handle_heartbeat_componentandok).Times(1);

  plugin_route(uas, &m_stxt, Framing::ok);
  plugin_route(uas, &m_stxt, Framing::bad_crc);
  plugin_route(uas, &m_hb21, Framing::ok);          // AnyOk
  plugin_route(uas, &m_hb12, Framing::ok);          // AnyOk, SystemAndOk
  plugin_route(uas, &m_hb11, Framing::ok);          // AnyOk, SystemAndOk, ComponentAndOk
  plugin_route(uas, &m_hb11, Framing::bad_crc);     // none

  testing::Mock::VerifyAndClearExpectations(&(*uas));
  testing::Mock::VerifyAndClearExpectations(&(*plugin1));
  testing::Mock::VerifyAndClearExpectations(&(*plugin2));
}

// A handler that throws must not escape plugin_route (that would terminate the
// node) and must not stop later handlers of the same message.
TEST_F(TestUAS, route_message__handler_exception_is_contained)
{
  auto uas = create_node();
  auto plugin1 = std::make_shared<MockPlugin>(uas);
  auto subs1 = plugin1->rawsubs();
  auto plugin2 = std::make_shared<MockPlugin>(uas);
  auto subs2 = plugin2->rawsubs();

  testing::Mock::AllowLeak(&(*uas));
  testing::Mock::AllowLeak(&(*plugin1));
  testing::Mock::AllowLeak(&(*plugin2));

  mavlink::common::msg::STATUSTEXT stxt{};
  auto m_stxt = convert_message(stxt, 0x0000);

  EXPECT_CALL(*uas, create_plugin_instance("test1")).WillRepeatedly(Return(plugin1));
  EXPECT_CALL(*uas, create_plugin_instance("test2")).WillRepeatedly(Return(plugin2));
  EXPECT_CALL(*plugin1, get_subscriptions()).WillRepeatedly(Return(subs1));
  EXPECT_CALL(*plugin2, get_subscriptions()).WillRepeatedly(Return(subs2));

  add_plugin(uas, "test1");
  add_plugin(uas, "test2");

  EXPECT_CALL(*plugin1, handle_statustext_raw)
  .WillOnce(testing::Throw(std::runtime_error("bad field")))
  .WillOnce(testing::Throw(42));
  EXPECT_CALL(*plugin2, handle_statustext_raw).Times(2);

  EXPECT_NO_THROW(plugin_route(uas, &m_stxt, Framing::ok));
  EXPECT_NO_THROW(plugin_route(uas, &m_stxt, Framing::ok));

  testing::Mock::VerifyAndClearExpectations(&(*uas));
  testing::Mock::VerifyAndClearExpectations(&(*plugin1));
  testing::Mock::VerifyAndClearExpectations(&(*plugin2));
}

// A Mavlink message that cannot be converted (signature that is neither empty
// nor a full block) is dropped without reaching any handler and without throwing.
TEST_F(TestUAS, recv_message__malformed_is_dropped)
{
  auto uas = create_node();
  auto plugin1 = std::make_shared<MockPlugin>(uas);
  auto subs1 = plugin1->rawsubs();

  testing::Mock::AllowLeak(&(*uas));
  testing::Mock::AllowLeak(&(*plugin1));

  EXPECT_CALL(*uas, create_plugin_instance("test1")).WillRepeatedly(Return(plugin1));
  EXPECT_CALL(*plugin1, get_subscriptions()).WillRepeatedly(Return(subs1));

  add_plugin(uas, "test1");

  EXPECT_CALL(*plugin1, handle_statustext_raw).Times(0);

  auto rmsg = std::make_unique<mavros_msgs::msg::Mavlink>();
  rmsg->framing_status = mavros_msgs::msg::Mavlink::FRAMING_OK;
  rmsg->msgid = mavlink::common::msg::STATUSTEXT::MSG_ID;
  rmsg->signature.resize(5);

  EXPECT_NO_THROW(recv_message(uas, std::move(rmsg)));

  testing::Mock::VerifyAndClearExpectations(&(*uas));
  testing::Mock::VerifyAndClearExpectations(&(*plugin1));
}

// UAS::is_addressed_to_us: target ids are ours or broadcast (0).
TEST_F(TestUAS, is_addressed_to_us)
{
  auto uas = create_node();
  testing::Mock::AllowLeak(&(*uas));

  const uint8_t sys = uas->get_system_id();
  const uint8_t comp = uas->get_component_id();

  EXPECT_TRUE(uas->is_addressed_to_us(sys, comp));
  EXPECT_TRUE(uas->is_addressed_to_us(0, 0));
  EXPECT_TRUE(uas->is_addressed_to_us(sys, 0));
  EXPECT_TRUE(uas->is_addressed_to_us(0, comp));
  EXPECT_FALSE(uas->is_addressed_to_us(sys + 1, comp));
  EXPECT_FALSE(uas->is_addressed_to_us(sys, comp + 1));
  EXPECT_FALSE(uas->is_addressed_to_us(sys + 1, 0));
}

TEST_F(TestUAS, synchronise_stamp_negative_offset)
{
  auto uas = create_node();

  // Scenario: FCU was on boot time, so offset is approx current epoch (e.g. 1.7e9 seconds)
  int64_t offset_ns = 1700000000LL * 1000000000LL;
  uas->set_time_offset(offset_ns);

  // FCU jumps to GPS time (also approx 1.7e9 seconds)
  // Use uint64_t version of synchronise_stamp
  uint64_t time_usec = 1700000000ULL * 1000000ULL;

  // Total time = 3.4e9 seconds.
  // This overflows int32_t (max 2.14e9), becoming negative.
  // rclcpp::Time(int32_t, uint32_t) will see a negative second and throw.

  // This should not throw (once fixed)
  EXPECT_NO_THROW(
      {
        rclcpp::Time stamp = uas->synchronise_stamp(time_usec);
      });

  // ... and must not publish a stamp whose int32 seconds overflow,
  // it falls back to the current time
  builtin_interfaces::msg::Time msg = uas->synchronise_stamp(time_usec);
  EXPECT_GE(msg.sec, 0);
}

TEST_F(TestUAS, synchronise_stamp_small_negative_offset)
{
  auto uas = create_node();

  // Scenario: PX4 SITL in lockstep, the FCU clock is 5 ms ahead of ROS sim time
  uas->set_time_offset(-5000000);

  EXPECT_EQ(uas->synchronise_stamp(uint32_t{1000}).nanoseconds(), 995000000);
  EXPECT_EQ(uas->synchronise_stamp(uint64_t{1000000}).nanoseconds(), 995000000);
}

TEST_F(TestUAS, synchronise_stamp_out_of_range_falls_back_to_now)
{
  auto uas = create_node();

  // a stamp below zero (FCU just booted) and one beyond int32 seconds both fall back to now()
  uas->set_time_offset(-5000000);
  EXPECT_NEAR(uas->synchronise_stamp(uint32_t{1}).seconds(), uas->now().seconds(), 1.0);

  uas->set_time_offset(INT64_C(3000000000) * 1000000000);
  EXPECT_NEAR(uas->synchronise_stamp(uint32_t{1000}).seconds(), uas->now().seconds(), 1.0);
  EXPECT_NEAR(uas->synchronise_stamp(uint64_t{1000000}).seconds(), uas->now().seconds(), 1.0);

  // a corrupt time_usec must not overflow
  EXPECT_NEAR(
    uas->synchronise_stamp(std::numeric_limits<uint64_t>::max()).seconds(),
    uas->now().seconds(), 1.0);
}

TEST_F(TestUAS, tf_static_only)
{
  auto uas = create_tf_node(true);
  EXPECT_TRUE(uas->is_tf_static_only());

  auto received = receive_transforms(uas, false);
  EXPECT_TRUE(received.static_frame);
  EXPECT_FALSE(received.dynamic_frame);
  // no TransformListener, so no listener node or thread
  EXPECT_FALSE(has_tf_listener(uas));
}

TEST_F(TestUAS, tf_static_only_receives_own_static_tf)
{
  using namespace std::chrono_literals;
  auto uas = create_tf_node(true);
  // normally sent by startup(), whose timer create_tf_node() cancels; the odometry plugin uses them
  uas->setup_static_tf();

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(uas);
  auto received = [&uas]() {
      return uas->tf2_buffer.canTransform("map", "map_ned", tf2::TimePointZero) &&
             uas->tf2_buffer.canTransform("odom", "odom_ned", tf2::TimePointZero) &&
             uas->tf2_buffer.canTransform("base_link", "base_link_frd", tf2::TimePointZero);
    };
  auto deadline = std::chrono::steady_clock::now() + 5s;
  while (!received() && std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_TRUE(received());
}

TEST_F(TestUAS, tf_default_listens_to_tf)
{
  auto uas = create_tf_node(false);
  EXPECT_FALSE(uas->is_tf_static_only());

  auto received = receive_transforms(uas, true);
  EXPECT_TRUE(received.static_frame);
  EXPECT_TRUE(received.dynamic_frame);
  EXPECT_TRUE(has_tf_listener(uas));
}

TEST_F(TestUAS, px4_mode_strings)
{
  auto uas = create_node();
  testing::Mock::AllowLeak(&(*uas));

  uas->update_heartbeat(
    utils::enum_value(MAV_TYPE::QUADROTOR), utils::enum_value(MAV_AUTOPILOT::PX4),
    utils::enum_value(MAV_MODE_FLAG::CUSTOM_MODE_ENABLED));

  // PX4 custom_mode layout (src/modules/commander/px4_custom_mode.h):
  // main_mode in bits 16-23, sub_mode in bits 24-31.
  auto px4_mode = [](uint32_t main_mode, uint32_t sub_mode) -> uint32_t {
      return (main_mode << 16) | (sub_mode << 24);
    };

  using State = mavros_msgs::msg::State;

  // Modes that can also be set by name.
  const std::vector<std::pair<uint32_t, std::string>> modes{
    {px4_mode(1, 0), "MANUAL"},
    {px4_mode(2, 0), "ALTCTL"},
    {px4_mode(3, 0), "POSCTL"},
    {px4_mode(3, 2), State::MODE_PX4_POSITION_SLOW},
    {px4_mode(4, 1), "AUTO.READY"},
    {px4_mode(4, 2), "AUTO.TAKEOFF"},
    {px4_mode(4, 3), "AUTO.LOITER"},
    {px4_mode(4, 4), "AUTO.MISSION"},
    {px4_mode(4, 5), "AUTO.RTL"},
    {px4_mode(4, 6), "AUTO.LAND"},
    {px4_mode(4, 7), "AUTO.RTGS"},
    {px4_mode(4, 8), "AUTO.FOLLOW_TARGET"},
    {px4_mode(4, 9), "AUTO.PRECLAND"},
    {px4_mode(4, 11), State::MODE_PX4_EXTERNAL1},
    {px4_mode(4, 12), State::MODE_PX4_EXTERNAL2},
    {px4_mode(4, 13), State::MODE_PX4_EXTERNAL3},
    {px4_mode(4, 14), State::MODE_PX4_EXTERNAL4},
    {px4_mode(4, 15), State::MODE_PX4_EXTERNAL5},
    {px4_mode(4, 16), State::MODE_PX4_EXTERNAL6},
    {px4_mode(4, 17), State::MODE_PX4_EXTERNAL7},
    {px4_mode(4, 18), State::MODE_PX4_EXTERNAL8},
    {px4_mode(4, 19), State::MODE_PX4_GUIDED_COURSE},
    {px4_mode(5, 0), "ACRO"},
    {px4_mode(6, 0), "OFFBOARD"},
    {px4_mode(7, 0), "STABILIZED"},
    {px4_mode(8, 0), "RATTITUDE"},
    {px4_mode(11, 0), State::MODE_PX4_ALTITUDE_CRUISE},
    {px4_mode(12, 0), State::MODE_PX4_MANUAL_PARKING},
  };

  const uint8_t base_mode = utils::enum_value(MAV_MODE_FLAG::CUSTOM_MODE_ENABLED);
  for (const auto & mode : modes) {
    EXPECT_EQ(uas->str_mode_v10(base_mode, mode.first), mode.second);

    uint32_t custom_mode = 0;
    EXPECT_TRUE(uas->cmode_from_str(mode.second, custom_mode)) << mode.second;
    EXPECT_EQ(custom_mode, mode.first) << mode.second;
  }

  // Modes that PX4 reports but does not accept in a set mode command.
  const std::vector<std::pair<uint32_t, std::string>> report_only_modes{
    {px4_mode(3, 1), State::MODE_PX4_ORBIT},
    {px4_mode(4, 10), State::MODE_PX4_VTOL_TAKEOFF},
    {px4_mode(4, 20), State::MODE_PX4_DESCEND},
    {px4_mode(10, 0), State::MODE_PX4_TERMINATION},
  };

  for (const auto & mode : report_only_modes) {
    EXPECT_EQ(uas->str_mode_v10(base_mode, mode.first), mode.second);

    uint32_t custom_mode = 0;
    EXPECT_FALSE(uas->cmode_from_str(mode.second, custom_mode)) << mode.second;
  }

  // Unknown sub modes fall back to the main mode name, if it has one.
  const std::vector<std::pair<uint32_t, std::string>> unknown_modes{
    {px4_mode(2, 1), "ALTCTL"},
    {px4_mode(3, 3), "POSCTL"},
    {px4_mode(3, 0) | 0x1234, "POSCTL"},  // reserved bits are ignored
    {px4_mode(4, 21), "CMODE(" + std::to_string(px4_mode(4, 21)) + ")"},
    {px4_mode(4, 0), "CMODE(" + std::to_string(px4_mode(4, 0)) + ")"},
    {px4_mode(13, 0), "CMODE(" + std::to_string(px4_mode(13, 0)) + ")"},
  };

  for (const auto & mode : unknown_modes) {
    EXPECT_EQ(uas->str_mode_v10(base_mode, mode.first), mode.second);
  }
}

}  // namespace uas
}  // namespace mavros

int main(int argc, char ** argv)
{
  // rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
