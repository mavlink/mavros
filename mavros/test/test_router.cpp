// mavros
// Copyright 2021 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * Test mavros router node
 */


#include <gtest/gtest.h>
#include <gmock/gmock.h>

#include <atomic>
#include <cstdlib>
#include <cstring>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <set>
#include <unordered_map>
#include <vector>

#include "rclcpp/executors.hpp"
#include "mavconn/interface.hpp"
#include "mavros/mavros_router.hpp"

using ::testing::_;

using namespace mavros::router; // NOLINT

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

using LT = Endpoint::Type;

class MockEndpoint : public Endpoint
{
public:
  using SharedPtr = std::shared_ptr<MockEndpoint>;

  MOCK_METHOD0(is_open, bool());
  MOCK_METHOD0(open, std::pair<bool, std::string>());
  MOCK_METHOD0(close, void());

  MOCK_METHOD4(
    send_message, void(const mavlink_message_t * msg,
    const Framing framing, const std::string & from_frame_id, peer_t peer));
  MOCK_METHOD3(
    recv_message, void(const mavlink_message_t * msg,
    const Framing framing, peer_t peer));
  MOCK_METHOD1(diag_run, void(diagnostic_updater::DiagnosticStatusWrapper &));
};

class StressEndpoint : public Endpoint
{
public:
  using SharedPtr = std::shared_ptr<StressEndpoint>;

  std::atomic<size_t> send_count {0};

  bool is_open() override
  {
    return true;
  }

  std::pair<bool, std::string> open() override
  {
    return {true, ""};
  }

  void close() override {}

  void send_message(
    const mavlink_message_t * msg [[maybe_unused]],
    const Framing framing [[maybe_unused]],
    const std::string & from_frame_id [[maybe_unused]],
    peer_t peer [[maybe_unused]]) override
  {
    send_count.fetch_add(1, std::memory_order_relaxed);
  }

  void diag_run(diagnostic_updater::DiagnosticStatusWrapper & stat [[maybe_unused]]) override {}
};

namespace mavros
{
namespace router
{

class TestRouter : public ::testing::Test
{
public:
  TestRouter()
  {
    // std::cout << "init" << std::endl;
    rclcpp::init(0, nullptr);
  }

  ~TestRouter()
  {
    // Release the Router nodes (DDS participants) before rclcpp::shutdown().
    // Leaked participants from concurrent test processes crash FastDDS discovery.
    routers_.clear();

    // NOTE(vooon): required to remove any remaining Nodes
    // std::cout << "kill" << std::endl;
    rclcpp::shutdown();
  }

  void reset_router_index(Router::SharedPtr router)
  {
    router->reset_index();
  }

  void attach_lifetime_endpoint(Router::SharedPtr router, Endpoint::SharedPtr ep)
  {
    router->startup_delay_timer->cancel();
    ep->parent = router.get();
    router->endpoints[1] = ep;
    this->reset_router_index(router);
  }

  void clear_lifetime_endpoints(Router::SharedPtr router)
  {
    router->endpoints.clear();
    this->reset_router_index(router);
  }

  Router::SharedPtr create_node()
  {
    auto router = std::make_shared<Router>("test_mavros_router");
    router->startup_delay_timer->cancel();
    routers_.push_back(router);

    auto make_and_add_mock_endpoint =
      [router](id_t id, const std::string & url, LT type,
      std::set<addr_t> remotes) {
        auto ep = std::make_shared<MockEndpoint>();

        ep->parent = router.get();
        ep->id = id;
        ep->link_type = type;
        ep->url = url;
        ep->remote_addrs = remotes;

        router->endpoints[id] = ep;

        // XXX(vooon): another strange thing: mock reports about not freed mock objects.
        //             let's silence it for now.
        testing::Mock::AllowLeak(&(*ep));
      };

    router->id_counter = 1000;
    make_and_add_mock_endpoint(1000, "mock://fcu1", LT::fcu, {0x0000, 0x0100, 0x0101});
    make_and_add_mock_endpoint(1001, "mock://fcu2", LT::fcu, {0x0000, 0x0200, 0x0201});
    make_and_add_mock_endpoint(1002, "/uas1", LT::uas, {0x0000, 0x0100, 0x01BF});
    make_and_add_mock_endpoint(1003, "/uas2", LT::uas, {0x0000, 0x0200, 0x02BF});
    make_and_add_mock_endpoint(1004, "mock://gcs1", LT::gcs, {0x0000, 0xFF00, 0xFFBE});
    make_and_add_mock_endpoint(1005, "mock://gcs2", LT::gcs, {0x0000, 0xFF00, 0xFFBD});
    this->reset_router_index(router);

    return router;
  }

  Router::SharedPtr create_node_no_endpoints(
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  {
    auto router = std::make_shared<Router>(options, "test_mavros_router");
    router->startup_delay_timer->cancel();
    routers_.push_back(router);

    // tests look endpoints up by id
    router->id_counter = 1000;

    // Call this manually
    router->param_init_once();

    return router;
  }

  MockEndpoint::SharedPtr getep(Router::SharedPtr router, id_t id)
  {
    auto ep = router->endpoints[id];
    return std::static_pointer_cast<MockEndpoint>(ep);
  }

  std::unordered_map<id_t, Endpoint::SharedPtr> & get_endpoints(Router::SharedPtr router)
  {
    return router->endpoints;
  }

  // Routers created via create_node()/create_node_no_endpoints() this test, so
  // the fixture can break their Endpoint<->Router cycles before shutdown.
  std::vector<Router::SharedPtr> routers_;

  mavlink_message_t convert_message(const mavlink::Message & msg, const addr_t source = 0x0101)
  {
    mavlink_message_t ret = {};
    mavlink::MsgMap map(ret);
    ret.sysid = source >> 8;
    ret.compid = source & 0xFF;
    msg.serialize(map);

    // std::cout << "in msg: " << msg.to_yaml() << std::endl;
    // std::cout << "msg len: " << +ret.len << std::endl;
    // for (size_t i = 0; i < ret.len; i++) {
    //   std::cout <<
    //     utils::format("byte: %2zu: %02x", i, (_MAV_PAYLOAD(&ret)[i] & 0xff)) << std::endl;
    // }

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

  inline size_t get_stat_msg_routed(Router::SharedPtr router)
  {
    return router->stat_msg_routed.load();
  }

  inline size_t get_stat_msg_sent(Router::SharedPtr router)
  {
    return router->stat_msg_sent.load();
  }

  inline size_t get_stat_msg_dropped(Router::SharedPtr router)
  {
    return router->stat_msg_dropped.load();
  }

  void run_clear_stale_remote_addrs(Router::SharedPtr router)
  {
    router->periodic_clear_stale_remote_addrs();
  }

  void track_node(Router::SharedPtr router)
  {
    router->startup_delay_timer->cancel();
    routers_.push_back(router);
  }

  int get_io_thread_policy(Router::SharedPtr router)
  {
    std::promise<int> policy;
    asio::post(
      *router->get_shared_io(), [&policy]() {
        int pol = -1;
        sched_param sp{};
        pthread_getschedparam(pthread_self(), &pol, &sp);
        policy.set_value(pol);
      });
    return policy.get_future().get();
  }
};

TEST_F(TestRouter, endpoint_back_reference_does_not_retain_router)
{
  auto router = std::make_shared<Router>("router_lifetime_test");
  auto endpoint = std::make_shared<StressEndpoint>();
  attach_lifetime_endpoint(router, endpoint);
  std::weak_ptr<Router> observer = router;
  router.reset();
  EXPECT_TRUE(observer.expired());
  // Clean up the baseline's cycle if the regression assertion fails.
  if (auto retained = observer.lock()) {
    clear_lifetime_endpoints(retained);
  }
}

TEST_F(TestRouter, ros_endpoint_rejects_open_after_router_destruction)
{
  auto router = std::make_shared<Router>("ros_endpoint_lifetime_test");
  auto endpoint = std::make_shared<ROSEndpoint>();
  attach_lifetime_endpoint(router, endpoint);
  std::weak_ptr<Router> observer = router;
  router.reset();
  EXPECT_TRUE(observer.expired());
  if (auto retained = observer.lock()) {
    clear_lifetime_endpoints(retained);
    return;
  }
  auto result = endpoint->open();
  EXPECT_FALSE(result.first);
  EXPECT_EQ(result.second, "parent not set");
}

TEST_F(TestRouter, mavconn_endpoint_rejects_open_after_router_destruction)
{
  auto router = std::make_shared<Router>("mavconn_endpoint_lifetime_test");
  auto endpoint = std::make_shared<MAVConnEndpoint>();
  attach_lifetime_endpoint(router, endpoint);
  std::weak_ptr<Router> observer = router;
  router.reset();
  EXPECT_TRUE(observer.expired());
  if (auto retained = observer.lock()) {
    clear_lifetime_endpoints(retained);
    return;
  }
  auto result = endpoint->open();
  EXPECT_FALSE(result.first);
  EXPECT_EQ(result.second, "parent not set");
}

TEST_F(TestRouter, set_parameter)
{
  auto router = this->create_node_no_endpoints();

  router->set_parameters(
    std::vector<rclcpp::Parameter>{
        rclcpp::Parameter("fcu_urls", std::vector<std::string>{"udp://:45001@", "tcp-l://:57601"}),
        rclcpp::Parameter("gcs_urls", std::vector<std::string>{"udp://:45002@", "tcp-l://:57602"}),
        rclcpp::Parameter("uas_urls", std::vector<std::string>{"/uas1", "/uas2"})
      });

  auto expected_values = std::vector<std::pair<std::string, LT>>{
    {"tcp-l://:57601", LT::fcu},    // NOTE(vooon): std::set change order of tcp and udp
    {"udp://:45001@", LT::fcu},
    {"tcp-l://:57602", LT::gcs},
    {"udp://:45002@", LT::gcs},
    {"/uas1", LT::uas},
    {"/uas2", LT::uas},
  };

  auto endpoints = get_endpoints(router);

  EXPECT_EQ(size_t(6), endpoints.size());
  for (auto & kv : endpoints) {
    auto & ep = kv.second;
    auto tc = expected_values.at(ep->id - 1000);

    EXPECT_EQ(tc.first, ep->url);
    EXPECT_EQ(tc.second, ep->link_type);
  }

  // XXX NOTE(vooon): i do not see destructor call!
  // std::cout << "ref cnt: " << router.use_count() << std::endl;
  // router.reset();
  // std::cout << "ref cnt: " << router.use_count() << std::endl;
}

#define DEFINE_EPS() \
  auto fcu1 = getep(router, 1000); \
  auto fcu2 = getep(router, 1001); \
  auto uas1 = getep(router, 1002); \
  auto uas2 = getep(router, 1003); \
  auto gcs1 = getep(router, 1004); \
  auto gcs2 = getep(router, 1005);

#define VERIFY_EPS() \
  testing::Mock::VerifyAndClearExpectations(&(*fcu1)); \
  testing::Mock::VerifyAndClearExpectations(&(*fcu2)); \
  testing::Mock::VerifyAndClearExpectations(&(*uas1)); \
  testing::Mock::VerifyAndClearExpectations(&(*uas2)); \
  testing::Mock::VerifyAndClearExpectations(&(*gcs1)); \
  testing::Mock::VerifyAndClearExpectations(&(*gcs2));

TEST_F(TestRouter, route_fcu_broadcast)
{
  auto router = this->create_node();

  auto hb = make_heartbeat();
  auto hbmsg = convert_message(hb, 0x0101);
  auto fr = Framing::ok;

  DEFINE_EPS();

  EXPECT_CALL(*fcu1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*fcu2, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*uas1, send_message(_, fr, _, _));
  EXPECT_CALL(*uas2, send_message(_, fr, _, _));
  EXPECT_CALL(*gcs1, send_message(_, fr, _, _));
  EXPECT_CALL(*gcs2, send_message(_, fr, _, _));

  router->route_message(fcu1, &hbmsg, fr);

  VERIFY_EPS();
}

TEST_F(TestRouter, route_uas_broadcast)
{
  auto router = this->create_node();

  auto hb = make_heartbeat();
  auto hbmsg = convert_message(hb, 0x01BF);
  auto fr = Framing::ok;

  DEFINE_EPS();

  EXPECT_CALL(*fcu1, send_message(_, fr, _, _));
  EXPECT_CALL(*fcu2, send_message(_, fr, _, _));
  EXPECT_CALL(*uas1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*uas2, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*gcs1, send_message(_, fr, _, _));
  EXPECT_CALL(*gcs2, send_message(_, fr, _, _));

  router->route_message(uas1, &hbmsg, fr);

  VERIFY_EPS();
}

TEST_F(TestRouter, route_gcs_broadcast)
{
  auto router = this->create_node();

  auto hb = make_heartbeat();
  auto hbmsg = convert_message(hb, 0xFFBE);
  auto fr = Framing::ok;

  DEFINE_EPS();

  EXPECT_CALL(*fcu1, send_message(_, fr, _, _));
  EXPECT_CALL(*fcu2, send_message(_, fr, _, _));
  EXPECT_CALL(*uas1, send_message(_, fr, _, _));
  EXPECT_CALL(*uas2, send_message(_, fr, _, _));
  EXPECT_CALL(*gcs1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*gcs2, send_message(_, fr, _, _)).Times(0);

  router->route_message(gcs1, &hbmsg, fr);

  VERIFY_EPS();
}

TEST_F(TestRouter, route_targeted_one_system)
{
  using MF = mavlink::common::MAV_MODE_FLAG;
  using utils::enum_value;

  auto router = this->create_node();

  auto set_mode = mavlink::common::msg::SET_MODE();
  set_mode.target_system = 0x01;
  set_mode.base_mode = enum_value(MF::SAFETY_ARMED) | enum_value(MF::TEST_ENABLED);
  set_mode.custom_mode = 4;

  auto smmsg = convert_message(set_mode, 0x0101);
  auto fr = Framing::ok;

  DEFINE_EPS();

  EXPECT_CALL(*fcu1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*fcu2, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*uas1, send_message(_, fr, _, _)).Times(1);
  EXPECT_CALL(*uas2, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*gcs1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*gcs2, send_message(_, fr, _, _)).Times(0);

  router->route_message(fcu1, &smmsg, fr);

  VERIFY_EPS();
}

TEST_F(TestRouter, route_targeted_two_system)
{
  using MF = mavlink::common::MAV_MODE_FLAG;
  using utils::enum_value;

  auto router = this->create_node();

  auto set_mode = mavlink::common::msg::SET_MODE();
  set_mode.target_system = 0xFF;
  set_mode.base_mode = enum_value(MF::SAFETY_ARMED) | enum_value(MF::TEST_ENABLED);
  set_mode.custom_mode = 4;

  auto smmsg = convert_message(set_mode, 0x01BF);
  auto fr = Framing::ok;

  DEFINE_EPS();

  EXPECT_CALL(*fcu1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*fcu2, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*uas1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*uas2, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*gcs1, send_message(_, fr, _, _)).Times(1);
  EXPECT_CALL(*gcs2, send_message(_, fr, _, _)).Times(1);

  router->route_message(uas1, &smmsg, fr);

  VERIFY_EPS();
}

TEST_F(TestRouter, route_targeted_system_component)
{
  auto router = this->create_node();

  auto ping = mavlink::common::msg::PING();
  ping.target_system = 0x02;
  ping.target_component = 0xBF;
  ping.seq = 1234;
  ping.time_usec = 123456789000000ULL;

  auto pmsg = convert_message(ping, 0x0101);
  auto fr = Framing::ok;

  DEFINE_EPS();

  EXPECT_CALL(*fcu1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*fcu2, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*uas1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*uas2, send_message(_, fr, _, _)).Times(1);
  EXPECT_CALL(*gcs1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*gcs2, send_message(_, fr, _, _)).Times(0);

  router->route_message(fcu1, &pmsg, fr);

  VERIFY_EPS();
}

// A targeted message goes only to a known destination: a system nobody
// heard of gets nothing, it is not turned into a broadcast.
TEST_F(TestRouter, route_targeted_unknown_system_is_dropped)
{
  using MF = mavlink::common::MAV_MODE_FLAG;
  using utils::enum_value;

  auto router = this->create_node();

  auto set_mode = mavlink::common::msg::SET_MODE();
  set_mode.target_system = 0x42;  // unknown target in test topology
  set_mode.base_mode = enum_value(MF::SAFETY_ARMED) | enum_value(MF::TEST_ENABLED);
  set_mode.custom_mode = 7;

  auto smmsg = convert_message(set_mode, 0x0101);
  auto fr = Framing::ok;

  DEFINE_EPS();

  EXPECT_CALL(*fcu1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*fcu2, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*uas1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*uas2, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*gcs1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*gcs2, send_message(_, fr, _, _)).Times(0);

  router->route_message(fcu1, &smmsg, fr);

  VERIFY_EPS();
  EXPECT_EQ(size_t(1), get_stat_msg_routed(router));
  EXPECT_EQ(size_t(0), get_stat_msg_sent(router));
  EXPECT_EQ(size_t(1), get_stat_msg_dropped(router));
}

TEST_F(TestRouter, route_drops_when_only_same_link_type_exists)
{
  auto router = this->create_node_no_endpoints();
  auto & endpoints = get_endpoints(router);

  auto make_ep = [router](id_t id, const std::string & url) {
      auto ep = std::make_shared<MockEndpoint>();
      ep->parent = router.get();
      ep->id = id;
      ep->link_type = LT::fcu;
      ep->url = url;
      ep->remote_addrs = {0x0000, 0x0100, 0x0101};
      testing::Mock::AllowLeak(&(*ep));
      return ep;
    };

  auto fcu1 = make_ep(1000, "mock://fcu1");
  auto fcu2 = make_ep(1001, "mock://fcu2");
  endpoints[fcu1->id] = fcu1;
  endpoints[fcu2->id] = fcu2;

  auto hb = make_heartbeat();
  auto hbmsg = convert_message(hb, 0x0101);
  auto fr = Framing::ok;

  EXPECT_CALL(*fcu1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*fcu2, send_message(_, fr, _, _)).Times(0);

  router->route_message(fcu1, &hbmsg, fr);

  EXPECT_EQ(size_t(1), get_stat_msg_routed(router));
  EXPECT_EQ(size_t(0), get_stat_msg_sent(router));
  EXPECT_EQ(size_t(1), get_stat_msg_dropped(router));
}

TEST_F(TestRouter, route_truncated_target)
{
  auto router = this->create_node();

  // MAVLink 2 trims trailing zero targets; bytes past len must not be read as a target.
  auto ping = mavlink::common::msg::PING();
  ping.target_system = 0x00;
  ping.target_component = 0x00;
  ping.seq = 1234;
  ping.time_usec = 123456789000000ULL;

  auto pmsg = convert_message(ping, 0x0101);
  pmsg.len = 12;
  _MAV_PAYLOAD_NON_CONST(&pmsg)[12] = static_cast<char>(0x02);
  _MAV_PAYLOAD_NON_CONST(&pmsg)[13] = static_cast<char>(0xBF);
  auto fr = Framing::ok;

  DEFINE_EPS();

  EXPECT_CALL(*fcu1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*fcu2, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*uas1, send_message(_, fr, _, _));
  EXPECT_CALL(*uas2, send_message(_, fr, _, _));
  EXPECT_CALL(*gcs1, send_message(_, fr, _, _));
  EXPECT_CALL(*gcs2, send_message(_, fr, _, _));

  router->route_message(fcu1, &pmsg, fr);

  VERIFY_EPS();
}

// A targeted message goes to the peer the target was heard from, a broadcast
// to the endpoint as a whole.
TEST_F(TestRouter, route_targeted_goes_to_peer)
{
  auto router = this->create_node_no_endpoints();
  auto & endpoints = get_endpoints(router);

  auto make_ep = [this, router](id_t id, LT type, std::set<addr_t> remotes) {
      auto ep = std::make_shared<MockEndpoint>();
      ep->parent = router.get();
      ep->id = id;
      ep->link_type = type;
      ep->url = "mock://ep";
      ep->remote_addrs = remotes;
      testing::Mock::AllowLeak(&(*ep));
      return ep;
    };

  // a server endpoint with two ground stations behind it, both system 255
  auto fcu = make_ep(1000, LT::fcu, {0x0000, 0x0100, 0x0101});
  auto gcs = make_ep(
    1001, LT::gcs, {
        0x0000,
        remote_key(1, 0xFF00), remote_key(1, 0xFFBE),
        remote_key(2, 0xFF00), remote_key(2, 0xFFBD)});
  endpoints[fcu->id] = fcu;
  endpoints[gcs->id] = gcs;

  auto fr = Framing::ok;
  auto make_ping = [this](uint8_t sys, uint8_t comp) {
      auto ping = mavlink::common::msg::PING();
      ping.target_system = sys;
      ping.target_component = comp;
      return convert_message(ping, 0x0101);
    };

  {
    testing::InSequence seq;

    // to 255.190: only the peer that has that component
    EXPECT_CALL(*gcs, send_message(_, fr, _, peer_t(1))).Times(1);
    // to 255.189: the other one
    EXPECT_CALL(*gcs, send_message(_, fr, _, peer_t(2))).Times(1);
  }

  auto msg = make_ping(0xFF, 0xBE);
  router->route_message(fcu, &msg, fr);
  msg = make_ping(0xFF, 0xBD);
  router->route_message(fcu, &msg, fr);
  testing::Mock::VerifyAndClearExpectations(&(*gcs));

  // to system 255, any component: both peers, each once
  EXPECT_CALL(*gcs, send_message(_, fr, _, peer_t(1))).Times(1);
  EXPECT_CALL(*gcs, send_message(_, fr, _, peer_t(2))).Times(1);
  msg = make_ping(0xFF, 0x00);
  router->route_message(fcu, &msg, fr);
  testing::Mock::VerifyAndClearExpectations(&(*gcs));

  // to a component of system 255 nobody heard: to where the system is
  EXPECT_CALL(*gcs, send_message(_, fr, _, peer_t(1))).Times(1);
  EXPECT_CALL(*gcs, send_message(_, fr, _, peer_t(2))).Times(1);
  msg = make_ping(0xFF, 0x77);
  router->route_message(fcu, &msg, fr);
  testing::Mock::VerifyAndClearExpectations(&(*gcs));

  // broadcast: the whole endpoint, once. A system nobody heard of: nothing
  EXPECT_CALL(*gcs, send_message(_, fr, _, peer_t(0))).Times(1);
  auto hb = make_heartbeat();
  msg = convert_message(hb, 0x0101);
  router->route_message(fcu, &msg, fr);
  msg = make_ping(0x42, 0x01);
  router->route_message(fcu, &msg, fr);
  testing::Mock::VerifyAndClearExpectations(&(*gcs));

  // system 0 with a component is still a broadcast
  EXPECT_CALL(*gcs, send_message(_, fr, _, peer_t(0))).Times(1);
  msg = make_ping(0x00, 0x01);
  router->route_message(fcu, &msg, fr);
  testing::Mock::VerifyAndClearExpectations(&(*gcs));

  // nothing goes back to the endpoint a message came from, whichever its peer
  EXPECT_CALL(*gcs, send_message(_, _, _, _)).Times(0);
  EXPECT_CALL(*fcu, send_message(_, fr, _, peer_t(0))).Times(1);
  msg = convert_message(hb, 0xFFBE);
  router->route_message(gcs, &msg, fr);
}

// Remote addresses are remembered per peer, only from valid frames, and are
// gone together with the peer.
TEST_F(TestRouter, endpoint_learns_remotes_per_peer)
{
  auto router = create_node_no_endpoints();

  router->set_parameters(
    std::vector<rclcpp::Parameter>{
        rclcpp::Parameter("uas_urls", std::vector<std::string>{"/uas1"})
      });

  Endpoint::SharedPtr ep = get_endpoints(router)[1000];
  ASSERT_TRUE(ep);

  auto has = [&ep](addr_t key) {
      std::shared_lock<std::shared_mutex> lock(ep->remote_addrs_mutex);
      return ep->remote_addrs.count(key) != 0;
    };

  auto hb = make_heartbeat();
  auto from_1_191 = convert_message(hb, 0x01BF);
  auto from_2_1 = convert_message(hb, 0x0201);
  auto from_7_7 = convert_message(hb, 0x0707);
  auto from_0_0 = convert_message(hb, 0x0000);

  ep->Endpoint::recv_message(&from_1_191, Framing::ok, 3);
  ep->Endpoint::recv_message(&from_2_1, Framing::ok, 4);
  ep->Endpoint::recv_message(&from_2_1, Framing::ok);

  EXPECT_TRUE(has(remote_key(3, 0x0100)));
  EXPECT_TRUE(has(remote_key(3, 0x01BF)));
  EXPECT_TRUE(has(remote_key(4, 0x0200)));
  EXPECT_TRUE(has(remote_key(4, 0x0201)));
  // without a peer the key is the address itself
  EXPECT_TRUE(has(0x0200));
  EXPECT_TRUE(has(0x0201));
  EXPECT_FALSE(has(0x0100));

  // a frame that failed its checks teaches nothing, nor does system 0
  ep->Endpoint::recv_message(&from_7_7, Framing::bad_crc, 3);
  ep->Endpoint::recv_message(&from_7_7, Framing::bad_signature, 3);
  ep->Endpoint::recv_message(&from_0_0, Framing::ok, 3);
  EXPECT_FALSE(has(remote_key(3, 0x0700)));
  EXPECT_FALSE(has(remote_key(3, 0x0707)));
  EXPECT_FALSE(has(remote_key(3, 0x0000)));
  // they were routed all the same
  EXPECT_EQ(size_t(6), get_stat_msg_routed(router));

  // stale sweep works on the keys: peer 4 keeps talking, peer 3 does not
  run_clear_stale_remote_addrs(router);
  ep->Endpoint::recv_message(&from_2_1, Framing::ok, 4);
  run_clear_stale_remote_addrs(router);
  EXPECT_FALSE(has(remote_key(3, 0x0100)));
  EXPECT_FALSE(has(remote_key(3, 0x01BF)));
  EXPECT_TRUE(has(remote_key(4, 0x0200)));
  EXPECT_TRUE(has(remote_key(4, 0x0201)));

  // the peer is gone: so is everything heard from it, and nothing else
  ep->peer_closed(4);
  EXPECT_FALSE(has(remote_key(4, 0x0200)));
  EXPECT_FALSE(has(remote_key(4, 0x0201)));
  EXPECT_TRUE(has(0x0000));

  ep->Endpoint::recv_message(&from_2_1, Framing::ok);
  EXPECT_TRUE(has(0x0201));
  ep->peer_closed(0);
  EXPECT_TRUE(has(0x0201));
}

// One peer cannot make the router remember an unlimited number of addresses,
// and what a link's peers taught is gone when the link is opened anew.
TEST_F(TestRouter, endpoint_limits_remotes_and_forgets_peers)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({rclcpp::Parameter("max_remotes_per_peer", 6)});
  auto router = create_node_no_endpoints(options);

  router->set_parameters(
    std::vector<rclcpp::Parameter>{
        rclcpp::Parameter("uas_urls", std::vector<std::string>{"/uas1"})
      });

  Endpoint::SharedPtr ep = get_endpoints(router)[1000];
  ASSERT_TRUE(ep);

  auto count = [&ep](peer_t peer) {
      std::shared_lock<std::shared_mutex> lock(ep->remote_addrs_mutex);
      return std::count_if(
        ep->remote_addrs.begin(), ep->remote_addrs.end(),
        [peer](addr_t key) {return remote_peer(key) == peer && remote_addr(key) != 0;});
    };

  // systems 10..29 from peer 5, each brings two keys: three systems fit
  auto hb = make_heartbeat();
  for (int round = 0; round < 2; round++) {
    for (uint8_t sys = 10; sys < 30; sys++) {
      auto msg = convert_message(hb, (sys << 8) | 1);
      ep->Endpoint::recv_message(&msg, Framing::ok, 5);
    }
    EXPECT_EQ(count(5), 6);
  }
  // another peer has an allowance of its own
  auto msg = convert_message(hb, 0x2001);
  ep->Endpoint::recv_message(&msg, Framing::ok, 6);
  EXPECT_EQ(count(6), 2);
  // none of that kept a message from being routed
  EXPECT_EQ(size_t(41), get_stat_msg_routed(router));

  // the link behind the endpoint starts over: its peer ids mean nothing now
  msg = convert_message(hb, 0x3001);
  ep->Endpoint::recv_message(&msg, Framing::ok);
  ep->forget_peers();
  EXPECT_EQ(count(5), 0);
  EXPECT_EQ(count(6), 0);
  EXPECT_EQ(count(0), 2);

  // and they are learned again
  msg = convert_message(hb, 0x0A01);
  ep->Endpoint::recv_message(&msg, Framing::ok, 5);
  EXPECT_EQ(count(5), 2);
}

TEST_F(TestRouter, convert_zero_fills_tail)
{
  mavros_msgs::msg::Mavlink rmsg{};
  rmsg.len = 12;
  rmsg.payload64 = {0x0102030405060708ULL, 0x0000000011121314ULL};

  mavlink_message_t mmsg;
  std::memset(&mmsg, 0xA5, sizeof(mmsg));

  ASSERT_TRUE(mavros_msgs::mavlink::convert(rmsg, mmsg));

  const auto * payload = reinterpret_cast<const uint8_t *>(_MAV_PAYLOAD(&mmsg));
  for (size_t i = 16; i < sizeof(mmsg.payload64); i++) {
    EXPECT_EQ(0, payload[i]) << "payload byte " << i;
  }
  for (size_t i = 0; i < sizeof(mmsg.signature); i++) {
    EXPECT_EQ(0, mmsg.signature[i]) << "signature byte " << i;
  }
}

TEST_F(TestRouter, endpoint_recv_message)
{
  auto router = create_node_no_endpoints();

  router->set_parameters(
    std::vector<rclcpp::Parameter>{
        rclcpp::Parameter("uas_urls", std::vector<std::string>{"/uas1"})
      });

  auto uas1 = getep(router, 1000);

  uas1->stale_addrs.emplace(0x0100);
  uas1->stale_addrs.emplace(0x01BF);

  ASSERT_NE(uas1->stale_addrs.end(), uas1->stale_addrs.find(0x0100));
  ASSERT_NE(uas1->stale_addrs.end(), uas1->stale_addrs.find(0x01BF));
  ASSERT_NE(uas1->remote_addrs.end(), uas1->remote_addrs.find(0x0000));
  ASSERT_EQ(uas1->remote_addrs.end(), uas1->remote_addrs.find(0x0100));
  ASSERT_EQ(uas1->remote_addrs.end(), uas1->remote_addrs.find(0x01BF));

  auto hb = make_heartbeat();
  auto hbmsg = convert_message(hb, 0x01BF);
  auto fr = Framing::ok;

  uas1->recv_message(&hbmsg, fr, 0);

  ASSERT_EQ(uas1->stale_addrs.end(), uas1->stale_addrs.find(0x0100));
  ASSERT_EQ(uas1->stale_addrs.end(), uas1->stale_addrs.find(0x01BF));
  ASSERT_NE(uas1->remote_addrs.end(), uas1->remote_addrs.find(0x0000));
  ASSERT_NE(uas1->remote_addrs.end(), uas1->remote_addrs.find(0x0100));
  ASSERT_NE(uas1->remote_addrs.end(), uas1->remote_addrs.find(0x01BF));

  ASSERT_EQ(size_t(1), get_stat_msg_routed(router));
  ASSERT_EQ(size_t(0), get_stat_msg_sent(router));
  ASSERT_EQ(size_t(1), get_stat_msg_dropped(router));
}

TEST_F(TestRouter, clear_stale_remote_addrs_keeps_active_and_reaps_stale)
{
  auto router = this->create_node();
  auto uas1 = getep(router, 1002);

  // baseline from fixture
  ASSERT_NE(uas1->remote_addrs.end(), uas1->remote_addrs.find(0x0000));
  ASSERT_NE(uas1->remote_addrs.end(), uas1->remote_addrs.find(0x0100));
  ASSERT_NE(uas1->remote_addrs.end(), uas1->remote_addrs.find(0x01BF));

  // add one stale-only remote address
  uas1->remote_addrs.emplace(0x1234);

  // pass #1 only primes stale set from current remotes
  run_clear_stale_remote_addrs(router);
  ASSERT_NE(uas1->remote_addrs.end(), uas1->remote_addrs.find(0x1234));
  ASSERT_NE(uas1->stale_addrs.end(), uas1->stale_addrs.find(0x1234));

  // emulate activity on one address between timer passes
  auto hb = make_heartbeat();
  auto hbmsg = convert_message(hb, 0x01BF);
  uas1->Endpoint::recv_message(&hbmsg, Framing::ok);
  ASSERT_EQ(uas1->stale_addrs.end(), uas1->stale_addrs.find(0x01BF));

  // pass #2 removes untouched stale-only address but keeps active one
  run_clear_stale_remote_addrs(router);

  ASSERT_EQ(uas1->remote_addrs.end(), uas1->remote_addrs.find(0x1234));
  ASSERT_NE(uas1->remote_addrs.end(), uas1->remote_addrs.find(0x01BF));
}

TEST_F(TestRouter, route_stress_multithreaded_broadcast)
{
  if (const char * skip = std::getenv("MAVROS_SKIP_STRESS_TESTS");
    skip && std::string(skip) == "1")
  {
    GTEST_SKIP() << "skipped by MAVROS_SKIP_STRESS_TESTS=1";
  }

  auto router = create_node_no_endpoints();

  auto make_ep = [router](id_t id, LT type) {
      auto ep = std::make_shared<StressEndpoint>();
      ep->parent = router.get();
      ep->id = id;
      ep->link_type = type;
      ep->remote_addrs = {0x0000};
      return ep;
    };

  auto & endpoints = get_endpoints(router);

  auto src = make_ep(1000, LT::fcu);
  auto dst1 = make_ep(1001, LT::gcs);
  auto dst2 = make_ep(1002, LT::gcs);
  auto dst3 = make_ep(1003, LT::uas);
  auto dst4 = make_ep(1004, LT::uas);
  endpoints[src->id] = src;
  endpoints[dst1->id] = dst1;
  endpoints[dst2->id] = dst2;
  endpoints[dst3->id] = dst3;
  endpoints[dst4->id] = dst4;
  this->reset_router_index(router);

  auto hb = make_heartbeat();
  auto hbmsg = convert_message(hb, 0x0101);
  constexpr auto fr = Framing::ok;

  constexpr size_t thread_count = 8;
  constexpr size_t iterations_per_thread = 2000;
  const auto expected_routed = thread_count * iterations_per_thread;
  const auto expected_sent_per_endpoint = expected_routed;
  const auto expected_sent_total = expected_routed * 4;

  std::vector<std::thread> workers;
  workers.reserve(thread_count);

  for (size_t i = 0; i < thread_count; i++) {
    workers.emplace_back([&]() {
        for (size_t n = 0; n < iterations_per_thread; n++) {
          router->route_message(src, &hbmsg, fr);
        }
    });
  }

  for (auto & w : workers) {
    w.join();
  }

  EXPECT_EQ(get_stat_msg_routed(router), expected_routed);
  EXPECT_EQ(get_stat_msg_sent(router), expected_sent_total);
  EXPECT_EQ(get_stat_msg_dropped(router), 0U);

  EXPECT_EQ(dst1->send_count.load(), expected_sent_per_endpoint);
  EXPECT_EQ(dst2->send_count.load(), expected_sent_per_endpoint);
  EXPECT_EQ(dst3->send_count.load(), expected_sent_per_endpoint);
  EXPECT_EQ(dst4->send_count.load(), expected_sent_per_endpoint);
}

TEST_F(TestRouter, rt_sched_fifo_priority_default_off)
{
  auto router = std::make_shared<Router>("rt_default_test");
  track_node(router);

  EXPECT_EQ(0, router->get_parameter("rt_sched_fifo_priority").as_int());
  EXPECT_FALSE(router->set_parameter(rclcpp::Parameter("rt_sched_fifo_priority", 10)).successful);
  EXPECT_EQ(SCHED_OTHER, get_io_thread_policy(router));
}

TEST_F(TestRouter, rt_sched_fifo_priority_applies_to_io_thread)
{
  // Expected result depends on whether this process may use SCHED_FIFO at all.
  int probe = -1;
  std::thread([&probe]() {probe = mavconn::utils::set_this_thread_sched_fifo(1);}).join();

  auto router = std::make_shared<Router>(
    rclcpp::NodeOptions().parameter_overrides({{"rt_sched_fifo_priority", 1}}),
    "rt_override_test");
  track_node(router);

  EXPECT_EQ(1, router->get_parameter("rt_sched_fifo_priority").as_int());
  EXPECT_EQ(probe == 0 ? SCHED_FIFO : SCHED_OTHER, get_io_thread_policy(router));
}

#if 0  // TODO(vooon):
TEST_F(TestRouter, uas_recv_message)
{
  auto router = this->create_node();

  auto ping = mavlink::common::msg::PING();
  ping.target_system = 0x02;
  ping.target_component = 0x00;
  ping.seq = 1234;
  ping.time_usec = 123456789000000ULL;

  auto pmsg = convert_message(ping, 0x0101);
  auto fr = Framing::ok;

  mavros_msgs::msg::Mavlink rmsg{};
  mavros_msgs::mavlink::convert(pmsg, rmsg, utils::enum_value(fr));

  DEFINE_EPS();

  EXPECT_CALL(*fcu1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*fcu2, send_message(_, fr, _, _)).Times(1);
  EXPECT_CALL(*uas1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*uas2, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*gcs1, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*gcs2, send_message(_, fr, _, _)).Times(0);

  EXPECT_CALL(*uas1, recv_message(_, fr, _));

  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(router);

  auto pub = router->create_publisher<mavros_msgs::msg::Mavlink>("/uas2/mavlink_sink", 1);
  pub->publish(rmsg);

  exec.spin();

  VERIFY_EPS();
}
#endif

TEST_F(TestRouter, sysid32_low_byte_collision_and_target32_routing)
{
  auto router = this->create_node_no_endpoints();
  auto make_ep = [this, router](id_t id, LT type, std::set<addr_t> remotes) {
      auto ep = std::make_shared<MockEndpoint>();
      ep->parent = router.get();
      ep->id = id;
      ep->link_type = type;
      ep->url = "mock://ep" + std::to_string(id);
      ep->remote_addrs = std::move(remotes);
      this->get_endpoints(router)[id] = ep;
      testing::Mock::AllowLeak(&(*ep));
      return ep;
    };

  constexpr uint32_t sys_a = 0x00000101U;
  constexpr uint32_t sys_b = 0x00000201U;
  auto fcu_a = make_ep(1000, LT::fcu, {0x0000});
  auto fcu_b = make_ep(1001, LT::fcu, {0x0000});
  auto gcs = make_ep(1002, LT::gcs, {0x0000, make_addr(0xFF, 0), make_addr(0xFF, 0xBE)});

  auto hb_a = convert_message(make_heartbeat(), make_addr(sys_a, 1));
  auto hb_b = convert_message(make_heartbeat(), make_addr(sys_b, 1));
  hb_a.sysid = sys_a;
  hb_b.sysid = sys_b;

  auto fr = Framing::ok;
  EXPECT_CALL(*gcs, send_message(_, fr, _, _)).Times(4);
  EXPECT_CALL(*fcu_a, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*fcu_b, send_message(_, fr, _, _)).Times(0);

  fcu_a->Endpoint::recv_message(&hb_a, fr, 0);
  fcu_b->Endpoint::recv_message(&hb_b, fr, 0);
  fcu_a->Endpoint::recv_message(&hb_a, fr, 0);
  fcu_b->Endpoint::recv_message(&hb_b, fr, 0);

  EXPECT_EQ(1U, fcu_a->remote_addrs.count(make_addr(sys_a, 1)));
  EXPECT_EQ(0U, fcu_a->remote_addrs.count(make_addr(sys_b, 1)));
  EXPECT_EQ(1U, fcu_b->remote_addrs.count(make_addr(sys_b, 1)));
  EXPECT_EQ(0U, fcu_b->remote_addrs.count(make_addr(sys_a, 1)));

  testing::Mock::VerifyAndClearExpectations(gcs.get());
  testing::Mock::VerifyAndClearExpectations(fcu_a.get());
  testing::Mock::VerifyAndClearExpectations(fcu_b.get());

  auto ping = mavlink::common::msg::PING();
  ping.target_system = static_cast<uint8_t>(sys_b & 0xff);
  ping.target_component = 1;
  ping.seq = 42;
  ping.time_usec = 1000ULL;

  auto pmsg = convert_message(ping, make_addr(0xFF, 0xBE));
  pmsg.incompat_flags |= MAVLINK_IFLAG_TARGET32;
  pmsg.target_sysid = sys_b;

  EXPECT_CALL(*fcu_a, send_message(_, fr, _, _)).Times(0);
  EXPECT_CALL(*fcu_b, send_message(_, fr, _, _)).Times(1);
  EXPECT_CALL(*gcs, send_message(_, fr, _, _)).Times(0);

  router->route_message(gcs, &pmsg, fr);
}

}  // namespace router
}  // namespace mavros

int main(int argc, char ** argv)
{
  // rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
