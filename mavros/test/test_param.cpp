//
// mavros
// Copyright 2026 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * Tests for the parameter plugin ROS API (set/get/pull) plus the pure
 * `Parameter` MAVLink <-> rclcpp conversion logic.
 *
 * The plugin is compiled into this TU by including its source, so both the
 * private `Parameter` class and the full service surface are available.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <future>
#include <iterator>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "test_plugin_helpers.hpp"
#include "../src/plugins/param.cpp"  // NOLINT(build/include)

using namespace std::chrono_literals;  // NOLINT

using mavros::utils::enum_value;
using mavlink::common::MAV_PARAM_EXT_TYPE;
using mavlink::common::MAV_PARAM_TYPE;
using mavlink::common::PARAM_ACK;
using mavlink::common::MAV_PARAM_ERROR;
using mavlink::common::msg::PARAM_ERROR;
using mavlink::common::msg::PARAM_EXT_ACK;
using mavlink::common::msg::PARAM_EXT_REQUEST_LIST;
using mavlink::common::msg::PARAM_EXT_REQUEST_READ;
using mavlink::common::msg::PARAM_EXT_SET;
using mavlink::common::msg::PARAM_EXT_VALUE;
using mavlink::common::msg::PARAM_REQUEST_LIST;
using mavlink::common::msg::PARAM_REQUEST_READ;
using mavlink::common::msg::PARAM_SET;
using mavlink::common::msg::PARAM_VALUE;
using mavros_msgs::srv::ParamPull;
using mavros_msgs::srv::ParamSetV2;

namespace mavros
{
namespace uas
{

// Encode an integer into the MAVLink param union (which is carried in the
// float `param_value` field).
float union_float_from_int(int type, int64_t v)
{
  mavlink::mavlink_param_union_t uv{};
  switch (type) {
    case enum_value(MAV_PARAM_TYPE::INT8): uv.param_int8 = static_cast<int8_t>(v); break;
    case enum_value(MAV_PARAM_TYPE::UINT8): uv.param_uint8 = static_cast<uint8_t>(v); break;
    case enum_value(MAV_PARAM_TYPE::INT16): uv.param_int16 = static_cast<int16_t>(v); break;
    case enum_value(MAV_PARAM_TYPE::UINT16): uv.param_uint16 = static_cast<uint16_t>(v); break;
    case enum_value(MAV_PARAM_TYPE::INT32): uv.param_int32 = static_cast<int32_t>(v); break;
    case enum_value(MAV_PARAM_TYPE::UINT32): uv.param_uint32 = static_cast<uint32_t>(v); break;
    default: uv.param_float = static_cast<float>(v); break;
  }
  return uv.param_float;
}

using ExtValue = mavros::std_plugins::Parameter::ExtValue;

// Encode a number as PARAM_EXT does: bytewise from the start of the field.
template<typename T>
ExtValue ext_bytes(T v)
{
  ExtValue raw{};
  std::memcpy(raw.data(), &v, sizeof(v));
  return raw;
}

ExtValue ext_text(const std::string & text)
{
  ExtValue raw{};
  std::memcpy(raw.data(), text.data(), std::min(text.size(), raw.size()));
  return raw;
}

// Pure conversion tests need no ROS stack.
class ParameterTest : public ::testing::Test
{
};

class ParamFlowTest : public TestUAS
{
public:
  UAS::SharedPtr uas;
  std::shared_ptr<mavros::std_plugins::ParamPlugin> plugin;
  std::shared_ptr<std::vector<mavros_msgs::msg::Mavlink>> out;
  rclcpp::Node::SharedPtr client;
  std::mutex requests_mutex;
  std::condition_variable requests_changed;

  void SetUp() override
  {
    uas = create_uas();
    uas->set_tgt(1, 1);

    plugin = std::make_shared<mavros::std_plugins::ParamPlugin>(uas.get());
    register_plugin(uas, plugin);

    // Deterministic fast timeouts so failure paths do not hang.
    auto pn = plugin->get_node();
    pn->set_parameter(rclcpp::Parameter("param_set_timeout", 0.1));
    pn->set_parameter(rclcpp::Parameter("param_list_timeout", 0.5));
    pn->set_parameter(rclcpp::Parameter("param_retries", 1));

    add_node(uas);
    add_node(plugin->get_node());
    client = make_client_node("param_client");
    out = std::make_shared<std::vector<mavros_msgs::msg::Mavlink>>();
    sink_subs_.push_back(
      uas->create_subscription<mavros_msgs::msg::Mavlink>(
        "/test_mavros_uas/mavlink_sink", rclcpp::QoS(1000).best_effort(),
        [this](const mavros_msgs::msg::Mavlink::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(requests_mutex);
          out->push_back(*msg);
          requests_changed.notify_all();
        }));
    start_spin();
  }

  void TearDown() override
  {
    stop_spin();
  }

  //! Wait for request messages and return a synchronized snapshot of that type.
  std::vector<mavros_msgs::msg::Mavlink> wait_requests(
    uint32_t msgid, size_t count, std::chrono::milliseconds timeout = 5s)
  {
    std::unique_lock<std::mutex> lock(requests_mutex);
    auto matches = [msgid](const auto & msg) {return msg.msgid == msgid;};
    requests_changed.wait_for(
      lock, timeout, [&]() {
        const auto received = std::count_if(out->begin(), out->end(), matches);
        return static_cast<size_t>(received) >= count;
      });
    std::vector<mavros_msgs::msg::Mavlink> result;
    std::copy_if(out->begin(), out->end(), std::back_inserter(result), matches);
    return result;
  }

  void inject(const mavlink::mavlink_message_t & mmsg)
  {
    route(uas, &mmsg, mavconn::Framing::ok);
    std::this_thread::sleep_for(10ms);
  }

  mavlink::mavlink_message_t fcu_param_value(
    const std::string & id, int type, float value, uint16_t index, uint16_t count,
    uint8_t sysid = 1)
  {
    PARAM_VALUE pv{};
    mavlink::set_string(pv.param_id, id.c_str());
    pv.param_type = type;
    pv.param_value = value;
    pv.param_index = index;
    pv.param_count = count;
    auto mmsg = convert_message(pv);
    mmsg.sysid = sysid;
    mmsg.compid = 1;
    mmsg.msgid = PARAM_VALUE::MSG_ID;
    return mmsg;
  }

  mavlink::mavlink_message_t fcu_param_ext_value(
    const std::string & id, MAV_PARAM_EXT_TYPE type, const ExtValue & value,
    uint16_t index, uint16_t count, uint8_t compid = 1)
  {
    PARAM_EXT_VALUE pv{};
    mavlink::set_string(pv.param_id, id.c_str());
    pv.param_type = enum_value(type);
    pv.param_value = value;
    pv.param_index = index;
    pv.param_count = count;
    auto mmsg = convert_message(pv);
    mmsg.sysid = 1;
    mmsg.compid = compid;
    mmsg.msgid = PARAM_EXT_VALUE::MSG_ID;
    return mmsg;
  }

  mavlink::mavlink_message_t fcu_param_ext_ack(
    const std::string & id, MAV_PARAM_EXT_TYPE type, const ExtValue & value, PARAM_ACK result)
  {
    PARAM_EXT_ACK ack{};
    mavlink::set_string(ack.param_id, id.c_str());
    ack.param_type = enum_value(type);
    ack.param_value = value;
    ack.param_result = enum_value(result);
    auto mmsg = convert_message(ack);
    mmsg.sysid = 1;
    mmsg.compid = 1;
    mmsg.msgid = PARAM_EXT_ACK::MSG_ID;
    return mmsg;
  }

  //! Error addressed to the UAS; param_index -1: param_id is the identifier
  mavlink::mavlink_message_t fcu_param_error(
    const std::string & id, int16_t index, MAV_PARAM_ERROR error, uint8_t target_system)
  {
    PARAM_ERROR perr{};
    perr.target_system = target_system;
    perr.target_component = uas->get_component_id();
    mavlink::set_string(perr.param_id, id.c_str());
    perr.param_index = index;
    perr.error = enum_value(error);
    auto mmsg = convert_message(perr);
    mmsg.sysid = 1;
    mmsg.compid = 1;
    mmsg.msgid = PARAM_ERROR::MSG_ID;
    return mmsg;
  }

  void set_autopilot(mavlink::minimal::MAV_AUTOPILOT autopilot)
  {
    uas->update_heartbeat(
      enum_value(mavlink::minimal::MAV_TYPE::QUADROTOR), enum_value(autopilot), 0);
  }

  rcl_interfaces::msg::ParameterValue get_parameter(const std::string & name)
  {
    auto get_parameters = client->create_client<rcl_interfaces::srv::GetParameters>(
      "/test_mavros_uas/param/get_parameters");
    EXPECT_TRUE(get_parameters->wait_for_service(5s));
    auto req = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
    req->names = {name};
    auto res = call_service(get_parameters, req, 5s);
    if (res == nullptr || res->values.size() != 1) {
      ADD_FAILURE() << "get_parameters failed for " << name;
      return rcl_interfaces::msg::ParameterValue();
    }
    return res->values[0];
  }

  template<class M>
  M decode(const mavros_msgs::msg::Mavlink & rmsg)
  {
    auto m = TestUAS::to_mavlink(rmsg);
    M out{};
    mavlink::MsgMap map(m);
    out.deserialize(map);
    return out;
  }

  size_t count_msgid(uint32_t msgid) const
  {
    size_t n = 0;
    for (const auto & m : *out) {
      if (m.msgid == msgid) {
        n++;
      }
    }
    return n;
  }
};

// Pure conversion: MAVLink PARAM_VALUE -> rclcpp value for every type.
TEST_F(ParameterTest, parameter_set_value_types)
{
  mavros::std_plugins::Parameter p("TEST");

  auto check = [&](int mtype, int64_t raw, rclcpp::ParameterType rtype, int64_t expected) {
      PARAM_VALUE pv{};
      pv.param_type = mtype;
      pv.param_value = union_float_from_int(mtype, raw);
      p.set_value(pv);
      EXPECT_EQ(p.param_value.get_type(), rtype);
      EXPECT_EQ(p.param_value.get<int64_t>(), expected);
    };

  check(enum_value(MAV_PARAM_TYPE::INT8), -5, rclcpp::PARAMETER_INTEGER, -5);
  check(enum_value(MAV_PARAM_TYPE::UINT8), 200, rclcpp::PARAMETER_INTEGER, 200);
  check(enum_value(MAV_PARAM_TYPE::INT16), -1000, rclcpp::PARAMETER_INTEGER, -1000);
  check(enum_value(MAV_PARAM_TYPE::UINT16), 40000, rclcpp::PARAMETER_INTEGER, 40000);
  check(enum_value(MAV_PARAM_TYPE::INT32), 123456, rclcpp::PARAMETER_INTEGER, 123456);
  check(enum_value(MAV_PARAM_TYPE::UINT32), 2000000000, rclcpp::PARAMETER_INTEGER, 2000000000);

  // real32
  PARAM_VALUE pf{};
  pf.param_type = enum_value(MAV_PARAM_TYPE::REAL32);
  pf.param_value = 3.5f;
  p.set_value(pf);
  EXPECT_EQ(p.param_value.get_type(), rclcpp::PARAMETER_DOUBLE);
  EXPECT_DOUBLE_EQ(p.param_value.get<double>(), 3.5);

  // unsupported
  PARAM_VALUE pu{};
  pu.param_type = 99;
  p.set_value(pu);
  EXPECT_EQ(p.param_value.get_type(), rclcpp::PARAMETER_NOT_SET);
}

// Pure conversion: rclcpp value -> PARAM_SET.
TEST_F(ParameterTest, parameter_to_param_set)
{
  auto check = [](const rclcpp::ParameterValue & v, int expected_type, float expected_union) {
      mavros::std_plugins::Parameter p("TEST", 0, 0, v);
      auto ps = p.to_param_set();
      EXPECT_EQ(mavlink::to_string(ps.param_id), "TEST");
      EXPECT_EQ(ps.param_type, expected_type);
      EXPECT_EQ(ps.param_value, expected_union);
    };

  check(
    rclcpp::ParameterValue(true), enum_value(MAV_PARAM_TYPE::UINT8),
    union_float_from_int(enum_value(MAV_PARAM_TYPE::UINT8), 1));
  check(
    rclcpp::ParameterValue(42), enum_value(MAV_PARAM_TYPE::INT32),
    union_float_from_int(enum_value(MAV_PARAM_TYPE::INT32), 42));
  check(rclcpp::ParameterValue(3.5), enum_value(MAV_PARAM_TYPE::REAL32), 3.5f);
}

// Pure conversion: PARAM_EXT value -> rclcpp value for every type.
TEST_F(ParameterTest, parameter_set_value_ext_types)
{
  using XT = MAV_PARAM_EXT_TYPE;
  mavros::std_plugins::Parameter p("TEST");

  auto check_int = [&](XT type, const ExtValue & raw, int64_t expected) {
      p.set_value_ext(enum_value(type), raw);
      EXPECT_TRUE(p.extended);
      EXPECT_EQ(p.ext_type, enum_value(type));
      EXPECT_EQ(p.param_value.get_type(), rclcpp::PARAMETER_INTEGER);
      EXPECT_EQ(p.param_value.get<int64_t>(), expected);
    };

  check_int(XT::UINT8, ext_bytes<uint8_t>(200), 200);
  check_int(XT::INT8, ext_bytes<int8_t>(-5), -5);
  check_int(XT::UINT16, ext_bytes<uint16_t>(40000), 40000);
  check_int(XT::INT16, ext_bytes<int16_t>(-1000), -1000);
  check_int(XT::UINT32, ext_bytes<uint32_t>(4000000000u), 4000000000);
  check_int(XT::INT32, ext_bytes<int32_t>(-123456), -123456);
  check_int(XT::INT64, ext_bytes<int64_t>(-(1ll << 40)), -(1ll << 40));
  check_int(XT::UINT64, ext_bytes<uint64_t>(1ull << 40), 1ll << 40);
  // no unsigned 64-bit type in ROS: wraps
  check_int(XT::UINT64, ext_bytes<uint64_t>(UINT64_MAX), -1);

  p.set_value_ext(enum_value(XT::REAL32), ext_bytes<float>(3.5f));
  EXPECT_EQ(p.param_value.get_type(), rclcpp::PARAMETER_DOUBLE);
  EXPECT_DOUBLE_EQ(p.param_value.get<double>(), 3.5);

  p.set_value_ext(enum_value(XT::REAL64), ext_bytes<double>(1e-300));
  EXPECT_EQ(p.param_value.get_type(), rclcpp::PARAMETER_DOUBLE);
  EXPECT_DOUBLE_EQ(p.param_value.get<double>(), 1e-300);

  // custom: text
  p.set_value_ext(enum_value(XT::CUSTOM), ext_text("caf\xc3\xa9 net"));
  EXPECT_EQ(p.param_value.get_type(), rclcpp::PARAMETER_STRING);
  EXPECT_EQ(p.param_value.get<std::string>(), "caf\xc3\xa9 net");

  p.set_value_ext(enum_value(XT::CUSTOM), ext_text(""));
  EXPECT_EQ(p.param_value.get_type(), rclcpp::PARAMETER_STRING);
  EXPECT_EQ(p.param_value.get<std::string>(), "");

  // all 128 bytes used, no terminator
  p.set_value_ext(enum_value(XT::CUSTOM), ext_text(std::string(128, 'x')));
  EXPECT_EQ(p.param_value.get_type(), rclcpp::PARAMETER_STRING);
  EXPECT_EQ(p.param_value.get<std::string>(), std::string(128, 'x'));

  // custom: not a text
  const std::vector<ExtValue> not_a_text{
    ext_text(std::string("ab\0cd", 5)),   // data after the terminator
    ext_text("\xff\xfe"),                 // not UTF-8
    ext_text("\xc0\xaf"),                 // overlong
    ext_text("a\x01"),                    // control character
  };
  for (const auto & raw : not_a_text) {
    p.set_value_ext(enum_value(XT::CUSTOM), raw);
    ASSERT_EQ(p.param_value.get_type(), rclcpp::PARAMETER_BYTE_ARRAY);
    auto bytes = p.param_value.get<std::vector<uint8_t>>();
    ASSERT_EQ(bytes.size(), raw.size());
    EXPECT_TRUE(std::equal(bytes.begin(), bytes.end(), raw.begin(), [](uint8_t a, char b) {
        return a == static_cast<uint8_t>(b);
      }));
  }

  // unsupported
  p.set_value_ext(99, ExtValue{});
  EXPECT_EQ(p.param_value.get_type(), rclcpp::PARAMETER_NOT_SET);
}

// Pure conversion: rclcpp value -> PARAM_EXT_SET.
TEST_F(ParameterTest, parameter_to_param_ext_set)
{
  using XT = MAV_PARAM_EXT_TYPE;
  using mavros::std_plugins::Parameter;

  // ext_type 0: the parameter is not known, the type comes from the value
  auto encode = [](const rclcpp::ParameterValue & v, uint8_t ext_type, PARAM_EXT_SET & ps) {
      Parameter p("TEST", 0, 0, v);
      p.extended = true;
      p.ext_type = ext_type;
      std::string reason;
      const bool ok = p.to_param_ext_set(ps, reason);
      EXPECT_EQ(ok, reason.empty());
      return ok;
    };
  auto check = [&](const rclcpp::ParameterValue & v, XT known, XT expected, const ExtValue & raw) {
      PARAM_EXT_SET ps{};
      ASSERT_TRUE(encode(v, enum_value(known), ps));
      EXPECT_EQ(mavlink::to_string(ps.param_id), "TEST");
      EXPECT_EQ(ps.param_type, enum_value(expected));
      EXPECT_EQ(ps.param_value, raw);
    };
  const auto unknown = static_cast<XT>(0);

  // the type that the device reported
  check(rclcpp::ParameterValue(200), XT::UINT8, XT::UINT8, ext_bytes<uint8_t>(200));
  check(rclcpp::ParameterValue(true), XT::UINT8, XT::UINT8, ext_bytes<uint8_t>(1));
  check(rclcpp::ParameterValue(-5), XT::INT8, XT::INT8, ext_bytes<int8_t>(-5));
  check(rclcpp::ParameterValue(40000), XT::UINT16, XT::UINT16, ext_bytes<uint16_t>(40000));
  check(rclcpp::ParameterValue(-1000), XT::INT16, XT::INT16, ext_bytes<int16_t>(-1000));
  check(
    rclcpp::ParameterValue(static_cast<int64_t>(4000000000)), XT::UINT32, XT::UINT32,
    ext_bytes<uint32_t>(4000000000u));
  check(rclcpp::ParameterValue(-123456), XT::INT32, XT::INT32, ext_bytes<int32_t>(-123456));
  check(
    rclcpp::ParameterValue(static_cast<int64_t>(1ll << 40)), XT::INT64, XT::INT64,
    ext_bytes<int64_t>(1ll << 40));
  check(
    rclcpp::ParameterValue(static_cast<int64_t>(-1)), XT::UINT64, XT::UINT64,
    ext_bytes<uint64_t>(UINT64_MAX));
  check(rclcpp::ParameterValue(3.5), XT::REAL32, XT::REAL32, ext_bytes<float>(3.5f));
  check(rclcpp::ParameterValue(1e-300), XT::REAL64, XT::REAL64, ext_bytes<double>(1e-300));
  // an integer is fine for a real parameter
  check(rclcpp::ParameterValue(7), XT::REAL64, XT::REAL64, ext_bytes<double>(7.0));
  check(rclcpp::ParameterValue("net"), XT::CUSTOM, XT::CUSTOM, ext_text("net"));
  check(
    rclcpp::ParameterValue(std::vector<uint8_t>{1, 0, 2}), XT::CUSTOM, XT::CUSTOM,
    ext_text(std::string("\x01\x00\x02", 3)));
  check(
    rclcpp::ParameterValue(std::string(128, 'x')), XT::CUSTOM, XT::CUSTOM,
    ext_text(std::string(128, 'x')));

  // the type from the value
  check(rclcpp::ParameterValue(true), unknown, XT::UINT8, ext_bytes<uint8_t>(1));
  check(rclcpp::ParameterValue(42), unknown, XT::INT64, ext_bytes<int64_t>(42));
  check(rclcpp::ParameterValue(3.5), unknown, XT::REAL64, ext_bytes<double>(3.5));
  check(rclcpp::ParameterValue("net"), unknown, XT::CUSTOM, ext_text("net"));

  // out of range
  PARAM_EXT_SET ps{};
  EXPECT_FALSE(encode(rclcpp::ParameterValue(256), enum_value(XT::UINT8), ps));
  EXPECT_FALSE(encode(rclcpp::ParameterValue(-1), enum_value(XT::UINT8), ps));
  EXPECT_FALSE(encode(rclcpp::ParameterValue(-129), enum_value(XT::INT8), ps));
  EXPECT_FALSE(encode(rclcpp::ParameterValue(-1), enum_value(XT::UINT32), ps));
  EXPECT_FALSE(
    encode(rclcpp::ParameterValue(static_cast<int64_t>(1ll << 31)), enum_value(XT::INT32), ps));
  EXPECT_FALSE(encode(rclcpp::ParameterValue(std::string(129, 'x')), enum_value(XT::CUSTOM), ps));

  // wrong type
  EXPECT_FALSE(encode(rclcpp::ParameterValue(1.5), enum_value(XT::INT32), ps));
  EXPECT_FALSE(encode(rclcpp::ParameterValue("1"), enum_value(XT::INT32), ps));
  EXPECT_FALSE(encode(rclcpp::ParameterValue("1.5"), enum_value(XT::REAL64), ps));
  EXPECT_FALSE(encode(rclcpp::ParameterValue(1), enum_value(XT::CUSTOM), ps));
  EXPECT_FALSE(encode(rclcpp::ParameterValue(std::vector<int64_t>{1}), 0, ps));
}

// Pure: which values can not go by the classic protocol.
TEST_F(ParameterTest, parameter_needs_extended)
{
  using mavros::std_plugins::Parameter;

  EXPECT_FALSE(Parameter::needs_extended(rclcpp::ParameterValue(true)));
  EXPECT_FALSE(Parameter::needs_extended(rclcpp::ParameterValue(42)));
  EXPECT_FALSE(Parameter::needs_extended(rclcpp::ParameterValue(3.5)));
  EXPECT_TRUE(Parameter::needs_extended(rclcpp::ParameterValue(static_cast<int64_t>(1ll << 31))));
  EXPECT_TRUE(Parameter::needs_extended(rclcpp::ParameterValue("text")));
  EXPECT_TRUE(Parameter::needs_extended(rclcpp::ParameterValue(std::vector<uint8_t>{1})));
}

// Pure conversion: excluded parameter ids.
TEST_F(ParameterTest, parameter_exclude_ids)
{
  EXPECT_TRUE(mavros::std_plugins::Parameter::check_exclude_param_id("CMD_TOTAL"));
  EXPECT_TRUE(mavros::std_plugins::Parameter::check_exclude_param_id("_HASH_CHECK"));
  EXPECT_FALSE(mavros::std_plugins::Parameter::check_exclude_param_id("MY_PARAM"));
}

// Set flow: force-set an integer param, FCU echoes the value.
TEST_F(ParamFlowTest, set_success_int)
{
  auto set_client = client->create_client<ParamSetV2>("/test_mavros_uas/param/set");
  ASSERT_TRUE(set_client->wait_for_service(5s));

  auto req = std::make_shared<ParamSetV2::Request>();
  req->param_id = "TEST_I";
  req->force_set = true;
  req->value.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  req->value.integer_value = 42;

  std::promise<ParamSetV2::Response::SharedPtr> prom;
  std::thread svc([&]() {prom.set_value(call_service(set_client, req, 10s));});

  auto ps = wait_msgid(*out, PARAM_SET::MSG_ID);
  ASSERT_EQ(ps.msgid, PARAM_SET::MSG_ID);
  auto pset = decode<PARAM_SET>(ps);
  EXPECT_EQ(mavlink::to_string(pset.param_id), "TEST_I");
  EXPECT_EQ(pset.param_type, enum_value(MAV_PARAM_TYPE::INT32));
  EXPECT_EQ(pset.param_value, union_float_from_int(enum_value(MAV_PARAM_TYPE::INT32), 42));
  EXPECT_EQ(pset.target_system, 1);

  inject(
    fcu_param_value(
      "TEST_I", enum_value(MAV_PARAM_TYPE::INT32),
      union_float_from_int(enum_value(MAV_PARAM_TYPE::INT32), 42), 0, 1));

  auto res = prom.get_future().get();
  svc.join();

  ASSERT_NE(res, nullptr);
  EXPECT_TRUE(res->success);
  EXPECT_EQ(res->value.integer_value, 42);
}

// Set flow: force-set a double param, FCU echoes the value.
TEST_F(ParamFlowTest, set_success_double)
{
  auto set_client = client->create_client<ParamSetV2>("/test_mavros_uas/param/set");
  ASSERT_TRUE(set_client->wait_for_service(5s));

  auto req = std::make_shared<ParamSetV2::Request>();
  req->param_id = "TEST_F";
  req->force_set = true;
  req->value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
  req->value.double_value = 3.5;

  std::promise<ParamSetV2::Response::SharedPtr> prom;
  std::thread svc([&]() {prom.set_value(call_service(set_client, req, 10s));});

  EXPECT_EQ(wait_msgid(*out, PARAM_SET::MSG_ID).msgid, PARAM_SET::MSG_ID);

  inject(fcu_param_value("TEST_F", enum_value(MAV_PARAM_TYPE::REAL32), 3.5f, 0, 1));

  auto res = prom.get_future().get();
  svc.join();

  ASSERT_NE(res, nullptr);
  EXPECT_TRUE(res->success);
  EXPECT_DOUBLE_EQ(res->value.double_value, 3.5);
}

// Set flow: a known real parameter keeps its type for an integer request.
TEST_F(ParamFlowTest, set_real_param_with_integer_value)
{
  inject(fcu_param_value("A_0", enum_value(MAV_PARAM_TYPE::REAL32), 1.0f, 0, 1));

  auto set_client = client->create_client<ParamSetV2>("/test_mavros_uas/param/set");
  ASSERT_TRUE(set_client->wait_for_service(5s));

  for (int64_t value : {0, 5}) {
    auto req = std::make_shared<ParamSetV2::Request>();
    req->param_id = "A_0";
    req->value.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
    req->value.integer_value = value;
    auto future = set_client->async_send_request(req);

    auto sets = wait_requests(PARAM_SET::MSG_ID, 1);
    ASSERT_EQ(sets.size(), 1u);
    auto pset = decode<PARAM_SET>(sets.front());
    EXPECT_EQ(mavlink::to_string(pset.param_id), "A_0");
    EXPECT_EQ(pset.param_type, enum_value(MAV_PARAM_TYPE::REAL32));
    EXPECT_FLOAT_EQ(pset.param_value, static_cast<float>(value));

    inject(
      fcu_param_value(
        "A_0", enum_value(MAV_PARAM_TYPE::REAL32), static_cast<float>(value), 0, 1));
    ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
    auto res = future.get();
    ASSERT_NE(res, nullptr);
    EXPECT_TRUE(res->success);
    EXPECT_DOUBLE_EQ(res->value.double_value, static_cast<double>(value));

    std::lock_guard<std::mutex> lock(requests_mutex);
    out->clear();
  }
}

// Set flow: the standard ROS parameter service maps an integer to a known real parameter.
TEST_F(ParamFlowTest, set_parameters_real_param_with_integer_value)
{
  inject(fcu_param_value("A_0", enum_value(MAV_PARAM_TYPE::REAL32), 1.0f, 0, 1));

  auto set_parameters = client->create_client<rcl_interfaces::srv::SetParameters>(
    "/test_mavros_uas/param/set_parameters");
  ASSERT_TRUE(set_parameters->wait_for_service(5s));
  auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  req->parameters.push_back(rclcpp::Parameter("A_0", 0).to_parameter_msg());
  auto future = set_parameters->async_send_request(req);

  auto sets = wait_requests(PARAM_SET::MSG_ID, 1);
  ASSERT_EQ(sets.size(), 1u);
  auto pset = decode<PARAM_SET>(sets.front());
  EXPECT_EQ(mavlink::to_string(pset.param_id), "A_0");
  EXPECT_EQ(pset.param_type, enum_value(MAV_PARAM_TYPE::REAL32));
  EXPECT_FLOAT_EQ(pset.param_value, 0.0f);

  inject(fcu_param_value("A_0", enum_value(MAV_PARAM_TYPE::REAL32), 0.0f, 0, 1));
  ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
  auto res = future.get();
  ASSERT_NE(res, nullptr);
  ASSERT_EQ(res->results.size(), 1u);
  EXPECT_TRUE(res->results[0].successful);
}

// Pull flow: FCU streams N params, pull reports them; get_parameters serves cache.
TEST_F(ParamFlowTest, pull_and_get)
{
  auto pull_client = client->create_client<ParamPull>("/test_mavros_uas/param/pull");
  ASSERT_TRUE(pull_client->wait_for_service(5s));

  auto req = std::make_shared<ParamPull::Request>();
  std::promise<ParamPull::Response::SharedPtr> prom;
  std::thread svc([&]() {prom.set_value(call_service(pull_client, req, 10s));});

  EXPECT_EQ(wait_msgid(*out, PARAM_REQUEST_LIST::MSG_ID).msgid, PARAM_REQUEST_LIST::MSG_ID);

  inject(fcu_param_value("A_0", enum_value(MAV_PARAM_TYPE::INT32),
        union_float_from_int(enum_value(MAV_PARAM_TYPE::INT32), 10), 0, 2));
  inject(fcu_param_value("A_1", enum_value(MAV_PARAM_TYPE::INT32),
        union_float_from_int(enum_value(MAV_PARAM_TYPE::INT32), 20), 1, 2));

  auto res = prom.get_future().get();
  svc.join();

  ASSERT_NE(res, nullptr);
  EXPECT_TRUE(res->success);
  EXPECT_EQ(res->param_received, 2u);

  // get_parameters serves the cached values
  auto get_parameters = client->create_client<rcl_interfaces::srv::GetParameters>(
    "/test_mavros_uas/param/get_parameters");
  ASSERT_TRUE(get_parameters->wait_for_service(5s));
  auto greq = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
  greq->names = {"A_0", "A_1", "MISSING"};
  auto gres = call_service(get_parameters, greq, 5s);
  ASSERT_NE(gres, nullptr);
  ASSERT_EQ(gres->values.size(), 3u);
  EXPECT_EQ(gres->values[0].integer_value, 10);
  EXPECT_EQ(gres->values[1].integer_value, 20);
  EXPECT_EQ(gres->values[2].type, rcl_interfaces::msg::ParameterType::PARAMETER_NOT_SET);
}

// Unsolicited replies must not amplify reads or prevent completing a pull.
TEST_F(ParamFlowTest, pull_retry_duplicate_burst_and_out_of_order)
{
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_set_timeout", 0.4));
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_list_timeout", 3.0));
  auto pull_client = client->create_client<ParamPull>("/test_mavros_uas/param/pull");
  ASSERT_TRUE(pull_client->wait_for_service(5s));
  auto future = pull_client->async_send_request(std::make_shared<ParamPull::Request>());
  ASSERT_EQ(wait_requests(PARAM_REQUEST_LIST::MSG_ID, 1).size(), 1u);

  inject(fcu_param_value("A_0", enum_value(MAV_PARAM_TYPE::REAL32), 10.0f, 0, 4));
  auto reads = wait_requests(PARAM_REQUEST_READ::MSG_ID, 1);
  ASSERT_EQ(reads.size(), 1u);
  EXPECT_EQ(decode<PARAM_REQUEST_READ>(reads.front()).param_index, 1);

  for (int i = 0; i < 8; i++) {
    inject(fcu_param_value("A_0", enum_value(MAV_PARAM_TYPE::REAL32), 11.0f, 0, 4));
  }
  inject(fcu_param_value("A_3", enum_value(MAV_PARAM_TYPE::REAL32), 40.0f, 3, 4));
  EXPECT_EQ(wait_requests(PARAM_REQUEST_READ::MSG_ID, 0).size(), 1u);

  inject(fcu_param_value("A_1", enum_value(MAV_PARAM_TYPE::REAL32), 20.0f, 1, 4));
  reads = wait_requests(PARAM_REQUEST_READ::MSG_ID, 2);
  ASSERT_EQ(reads.size(), 2u);
  EXPECT_EQ(decode<PARAM_REQUEST_READ>(reads.back()).param_index, 2);
  inject(fcu_param_value("A_2", enum_value(MAV_PARAM_TYPE::REAL32), 30.0f, 2, 4));

  ASSERT_EQ(future.wait_for(1s), std::future_status::ready);
  auto res = future.get();
  ASSERT_NE(res, nullptr);
  EXPECT_TRUE(res->success);
  EXPECT_EQ(res->param_received, 4u);
}

// Retry exhaustion must advance to the next missing index during a duplicate stream.
TEST_F(ParamFlowTest, pull_retry_duplicates_do_not_postpone_exhaustion)
{
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_list_timeout", 3.0));
  auto pull_client = client->create_client<ParamPull>("/test_mavros_uas/param/pull");
  ASSERT_TRUE(pull_client->wait_for_service(5s));
  auto future = pull_client->async_send_request(std::make_shared<ParamPull::Request>());
  ASSERT_EQ(wait_requests(PARAM_REQUEST_LIST::MSG_ID, 1).size(), 1u);

  inject(fcu_param_value("A_0", enum_value(MAV_PARAM_TYPE::REAL32), 10.0f, 0, 3));
  auto reads = wait_requests(PARAM_REQUEST_READ::MSG_ID, 1);
  ASSERT_EQ(reads.size(), 1u);
  EXPECT_EQ(decode<PARAM_REQUEST_READ>(reads.front()).param_index, 1);

  // Keep duplicates closer together than the 100 ms retry timeout.
  bool requested_next = false;
  const auto deadline = std::chrono::steady_clock::now() + 1s;
  while (!requested_next && std::chrono::steady_clock::now() < deadline) {
    inject(fcu_param_value("A_0", enum_value(MAV_PARAM_TYPE::REAL32), 10.0f, 0, 3));
    reads = wait_requests(PARAM_REQUEST_READ::MSG_ID, 0);
    requested_next = std::any_of(
      reads.begin(), reads.end(), [this](const auto & msg) {
        return decode<PARAM_REQUEST_READ>(msg).param_index == 2;
      });
  }
  EXPECT_TRUE(requested_next);
  EXPECT_EQ(reads.size(), 2u);

  // A late reply for the exhausted index still belongs in the cache.
  inject(fcu_param_value("A_1", enum_value(MAV_PARAM_TYPE::REAL32), 20.0f, 1, 3));
  inject(fcu_param_value("A_2", enum_value(MAV_PARAM_TYPE::REAL32), 30.0f, 2, 3));
  ASSERT_EQ(future.wait_for(1s), std::future_status::ready);
  EXPECT_TRUE(future.get()->success);
}

// Set timeout: no FCU echo, retries exhausted, report failure.
TEST_F(ParamFlowTest, set_timeout)
{
  auto set_client = client->create_client<ParamSetV2>("/test_mavros_uas/param/set");
  ASSERT_TRUE(set_client->wait_for_service(5s));

  auto req = std::make_shared<ParamSetV2::Request>();
  req->param_id = "TEST_I";
  req->force_set = true;
  req->value.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  req->value.integer_value = 7;

  std::promise<ParamSetV2::Response::SharedPtr> prom;
  std::thread svc([&]() {prom.set_value(call_service(set_client, req, 10s));});

  EXPECT_EQ(wait_msgid(*out, PARAM_SET::MSG_ID).msgid, PARAM_SET::MSG_ID);

  auto res = prom.get_future().get();
  svc.join();

  ASSERT_NE(res, nullptr);
  EXPECT_FALSE(res->success);
  // initial send + param_retries(1) resend
  EXPECT_GE(count_msgid(PARAM_SET::MSG_ID), 2u);
}

// Pull timeout: FCU never responds.
TEST_F(ParamFlowTest, pull_timeout)
{
  auto pull_client = client->create_client<ParamPull>("/test_mavros_uas/param/pull");
  ASSERT_TRUE(pull_client->wait_for_service(5s));

  auto req = std::make_shared<ParamPull::Request>();
  std::promise<ParamPull::Response::SharedPtr> prom;
  std::thread svc([&]() {prom.set_value(call_service(pull_client, req, 10s));});

  EXPECT_EQ(wait_msgid(*out, PARAM_REQUEST_LIST::MSG_ID).msgid, PARAM_REQUEST_LIST::MSG_ID);

  auto res = prom.get_future().get();
  svc.join();

  ASSERT_NE(res, nullptr);
  EXPECT_FALSE(res->success);

  // After a pull timeout, param_state must return to IDLE (not stay wedged in
  // RXLIST), allowing subsequent param/set calls to succeed.
  auto set_client = client->create_client<ParamSetV2>("/test_mavros_uas/param/set");
  ASSERT_TRUE(set_client->wait_for_service(5s));
  auto sreq = std::make_shared<ParamSetV2::Request>();
  sreq->param_id = "AFTER_TIMEOUT";
  sreq->force_set = true;
  sreq->value.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  sreq->value.integer_value = 99;
  out->clear();
  std::promise<ParamSetV2::Response::SharedPtr> sprom;
  std::thread ssvc([&]() {sprom.set_value(call_service(set_client, sreq, 10s));});
  EXPECT_EQ(wait_msgid(*out, PARAM_SET::MSG_ID).msgid, PARAM_SET::MSG_ID);
  inject(
    fcu_param_value(
      "AFTER_TIMEOUT", enum_value(MAV_PARAM_TYPE::INT32),
      union_float_from_int(enum_value(MAV_PARAM_TYPE::INT32), 99), 0, 1));
  auto sres = sprom.get_future().get();
  ssvc.join();
  ASSERT_NE(sres, nullptr);
  EXPECT_TRUE(sres->success);
}

// Excluded parameter rejected without force_set.
TEST_F(ParamFlowTest, set_excluded_param)
{
  auto set_client = client->create_client<ParamSetV2>("/test_mavros_uas/param/set");
  ASSERT_TRUE(set_client->wait_for_service(5s));

  auto req = std::make_shared<ParamSetV2::Request>();
  req->param_id = "CMD_TOTAL";
  req->force_set = false;
  req->value.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  req->value.integer_value = 1;

  auto res = call_service(set_client, req, 5s);
  ASSERT_NE(res, nullptr);
  EXPECT_FALSE(res->success);
}

// Unknown parameter rejected without force_set.
TEST_F(ParamFlowTest, set_unknown_param)
{
  auto set_client = client->create_client<ParamSetV2>("/test_mavros_uas/param/set");
  ASSERT_TRUE(set_client->wait_for_service(5s));

  auto req = std::make_shared<ParamSetV2::Request>();
  req->param_id = "NOT_KNOWN";
  req->force_set = false;
  req->value.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
  req->value.integer_value = 1;

  auto res = call_service(set_client, req, 5s);
  ASSERT_NE(res, nullptr);
  EXPECT_FALSE(res->success);
}

// A scheduled pull must preserve an active set and run after it completes.
TEST_F(ParamFlowTest, scheduled_pull_waits_for_active_set)
{
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_set_timeout", 15.0));
  inject(fcu_param_value("CACHED", enum_value(MAV_PARAM_TYPE::REAL32), 2.0f, 0, 2));
  auto set_client = client->create_client<ParamSetV2>("/test_mavros_uas/param/set");
  ASSERT_TRUE(set_client->wait_for_service(5s));
  auto req = std::make_shared<ParamSetV2::Request>();
  req->param_id = "SETTING";
  req->force_set = true;
  req->value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
  req->value.double_value = 3.0;
  auto set_result = set_client->async_send_request(req);
  ASSERT_EQ(wait_requests(PARAM_SET::MSG_ID, 1).size(), 1u);

  uas->update_connection_status(true);
  // The default boot timer expires after 10 s while the set is still pending.
  std::this_thread::sleep_for(11s);
  EXPECT_EQ(set_result.wait_for(0s), std::future_status::timeout);
  EXPECT_EQ(wait_requests(PARAM_REQUEST_LIST::MSG_ID, 0).size(), 0u);

  inject(fcu_param_value("SETTING", enum_value(MAV_PARAM_TYPE::REAL32), 3.0f, 1, 2));
  ASSERT_EQ(set_result.wait_for(5s), std::future_status::ready);
  ASSERT_TRUE(set_result.get()->success);

  auto get_client = client->create_client<rcl_interfaces::srv::GetParameters>(
    "/test_mavros_uas/param/get_parameters");
  ASSERT_TRUE(get_client->wait_for_service(5s));
  auto get_req = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
  get_req->names = {"CACHED"};
  auto cached = call_service(get_client, get_req);
  ASSERT_NE(cached, nullptr);
  ASSERT_EQ(cached->values.size(), 1u);
  EXPECT_EQ(cached->values[0].type, rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE);
  EXPECT_DOUBLE_EQ(cached->values[0].double_value, 2.0);

  ASSERT_EQ(wait_requests(PARAM_REQUEST_LIST::MSG_ID, 1, 15s).size(), 1u);
  inject(fcu_param_value("FRESH", enum_value(MAV_PARAM_TYPE::REAL32), 4.0f, 0, 1));
}

// Extended list is pulled after the classic one, and merged with it.
TEST_F(ParamFlowTest, pull_classic_then_extended)
{
  using XT = MAV_PARAM_EXT_TYPE;

  auto pull_client = client->create_client<ParamPull>("/test_mavros_uas/param/pull");
  ASSERT_TRUE(pull_client->wait_for_service(5s));
  auto future = pull_client->async_send_request(std::make_shared<ParamPull::Request>());
  ASSERT_EQ(wait_requests(PARAM_REQUEST_LIST::MSG_ID, 1).size(), 1u);
  EXPECT_EQ(wait_requests(PARAM_EXT_REQUEST_LIST::MSG_ID, 0).size(), 0u);

  inject(fcu_param_value("A_0", enum_value(MAV_PARAM_TYPE::INT32),
        union_float_from_int(enum_value(MAV_PARAM_TYPE::INT32), 10), 0, 2));
  inject(fcu_param_value("A_1", enum_value(MAV_PARAM_TYPE::REAL32), 2.5f, 1, 2));

  auto lists = wait_requests(PARAM_EXT_REQUEST_LIST::MSG_ID, 1);
  ASSERT_EQ(lists.size(), 1u);
  EXPECT_EQ(decode<PARAM_EXT_REQUEST_LIST>(lists.front()).target_system, 1);
  EXPECT_EQ(decode<PARAM_EXT_REQUEST_LIST>(lists.front()).target_component, 1);
  EXPECT_EQ(future.wait_for(0s), std::future_status::timeout);

  // The device serves its numeric parameters by both protocols.
  inject(fcu_param_ext_value("A_0", XT::INT32, ext_bytes<int32_t>(11), 0, 4));
  inject(fcu_param_ext_value("X_NAME", XT::CUSTOM, ext_text("net"), 1, 4));
  // index 2 is lost
  inject(fcu_param_ext_value("X_REAL", XT::REAL64, ext_bytes<double>(1e-300), 3, 4));

  auto reads = wait_requests(PARAM_EXT_REQUEST_READ::MSG_ID, 1);
  ASSERT_EQ(reads.size(), 1u);
  EXPECT_EQ(decode<PARAM_EXT_REQUEST_READ>(reads.front()).param_index, 2);
  EXPECT_EQ(wait_requests(PARAM_REQUEST_READ::MSG_ID, 0).size(), 0u);
  inject(fcu_param_ext_value("X_BIG", XT::INT64, ext_bytes<int64_t>(1ll << 40), 2, 4));

  ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
  auto res = future.get();
  ASSERT_NE(res, nullptr);
  EXPECT_TRUE(res->success);
  EXPECT_EQ(res->param_received, 5u);

  // the classic value stays
  EXPECT_EQ(get_parameter("A_0").integer_value, 10);
  EXPECT_DOUBLE_EQ(get_parameter("A_1").double_value, 2.5);
  auto name = get_parameter("X_NAME");
  EXPECT_EQ(name.type, rcl_interfaces::msg::ParameterType::PARAMETER_STRING);
  EXPECT_EQ(name.string_value, "net");
  EXPECT_EQ(get_parameter("X_BIG").integer_value, 1ll << 40);
  EXPECT_DOUBLE_EQ(get_parameter("X_REAL").double_value, 1e-300);

  auto describe = client->create_client<rcl_interfaces::srv::DescribeParameters>(
    "/test_mavros_uas/param/describe_parameters");
  ASSERT_TRUE(describe->wait_for_service(5s));
  auto dreq = std::make_shared<rcl_interfaces::srv::DescribeParameters::Request>();
  dreq->names = {"A_0", "X_BIG"};
  auto dres = call_service(describe, dreq, 5s);
  ASSERT_NE(dres, nullptr);
  ASSERT_EQ(dres->descriptors.size(), 2u);
  EXPECT_EQ(dres->descriptors[0].description, "");
  EXPECT_EQ(dres->descriptors[1].description, "PARAM_EXT type INT64");
}

// A device that does not answer is asked once per connection.
TEST_F(ParamFlowTest, pull_without_extended_answer)
{
  auto pull_client = client->create_client<ParamPull>("/test_mavros_uas/param/pull");
  ASSERT_TRUE(pull_client->wait_for_service(5s));

  auto pull = [&]() {
      auto req = std::make_shared<ParamPull::Request>();
      req->force_pull = true;
      auto future = pull_client->async_send_request(req);
      // the capture is cleared before each next pull
      EXPECT_EQ(wait_requests(PARAM_REQUEST_LIST::MSG_ID, 1).size(), 1u);
      inject(fcu_param_value("A_0", enum_value(MAV_PARAM_TYPE::REAL32), 1.0f, 0, 1));
      EXPECT_EQ(future.wait_for(5s), std::future_status::ready);
      return future.get();
    };

  auto res = pull();
  ASSERT_NE(res, nullptr);
  EXPECT_TRUE(res->success);
  EXPECT_EQ(res->param_received, 1u);
  // the request and param_retries(1) resend
  EXPECT_EQ(wait_requests(PARAM_EXT_REQUEST_LIST::MSG_ID, 2).size(), 2u);

  {
    std::lock_guard<std::mutex> lock(requests_mutex);
    out->clear();
  }
  res = pull();
  ASSERT_NE(res, nullptr);
  EXPECT_TRUE(res->success);
  EXPECT_EQ(wait_requests(PARAM_REQUEST_LIST::MSG_ID, 1).size(), 1u);
  EXPECT_EQ(wait_requests(PARAM_EXT_REQUEST_LIST::MSG_ID, 0).size(), 0u);

  // asked again after reconnect
  uas->update_connection_status(false);
  uas->update_connection_status(true);
  {
    std::lock_guard<std::mutex> lock(requests_mutex);
    out->clear();
  }
  res = pull();
  ASSERT_NE(res, nullptr);
  EXPECT_TRUE(res->success);
  EXPECT_EQ(wait_requests(PARAM_EXT_REQUEST_LIST::MSG_ID, 2).size(), 2u);
}

// A device may serve the extended protocol only.
TEST_F(ParamFlowTest, pull_extended_only)
{
  auto pull_client = client->create_client<ParamPull>("/test_mavros_uas/param/pull");
  ASSERT_TRUE(pull_client->wait_for_service(5s));
  auto future = pull_client->async_send_request(std::make_shared<ParamPull::Request>());

  // the classic request times out
  ASSERT_EQ(wait_requests(PARAM_EXT_REQUEST_LIST::MSG_ID, 1).size(), 1u);
  EXPECT_EQ(wait_requests(PARAM_REQUEST_LIST::MSG_ID, 0).size(), 2u);
  inject(fcu_param_ext_value("X_NAME", MAV_PARAM_EXT_TYPE::CUSTOM, ext_text("net"), 0, 1));

  ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
  auto res = future.get();
  ASSERT_NE(res, nullptr);
  EXPECT_TRUE(res->success);
  EXPECT_EQ(res->param_received, 1u);
}

// param_ext parameter switches the extended protocol off.
TEST_F(ParamFlowTest, extended_disabled)
{
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_ext", false));

  auto pull_client = client->create_client<ParamPull>("/test_mavros_uas/param/pull");
  ASSERT_TRUE(pull_client->wait_for_service(5s));
  auto future = pull_client->async_send_request(std::make_shared<ParamPull::Request>());
  ASSERT_EQ(wait_requests(PARAM_REQUEST_LIST::MSG_ID, 1).size(), 1u);
  inject(fcu_param_value("A_0", enum_value(MAV_PARAM_TYPE::REAL32), 1.0f, 0, 1));
  ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
  EXPECT_TRUE(future.get()->success);

  // values of the device are not taken
  inject(fcu_param_ext_value("X_NAME", MAV_PARAM_EXT_TYPE::CUSTOM, ext_text("net"), 0, 1));
  EXPECT_EQ(
    get_parameter("X_NAME").type, rcl_interfaces::msg::ParameterType::PARAMETER_NOT_SET);

  // a string can not be sent
  auto set_client = client->create_client<ParamSetV2>("/test_mavros_uas/param/set");
  ASSERT_TRUE(set_client->wait_for_service(5s));
  auto req = std::make_shared<ParamSetV2::Request>();
  req->param_id = "X_NAME";
  req->force_set = true;
  req->value.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
  req->value.string_value = "other";
  auto res = call_service(set_client, req, 5s);
  ASSERT_NE(res, nullptr);
  EXPECT_FALSE(res->success);

  EXPECT_EQ(wait_requests(PARAM_EXT_REQUEST_LIST::MSG_ID, 0).size(), 0u);
  EXPECT_EQ(wait_requests(PARAM_EXT_SET::MSG_ID, 0).size(), 0u);
  EXPECT_EQ(wait_requests(PARAM_SET::MSG_ID, 0).size(), 0u);
}

// Extended parameters of other components are not parameters of the target.
TEST_F(ParamFlowTest, extended_value_of_other_component_is_ignored)
{
  inject(fcu_param_ext_value("CAM_MODE", MAV_PARAM_EXT_TYPE::UINT8, ext_bytes<uint8_t>(1), 0, 1,
      100));
  inject(fcu_param_ext_value("X_MODE", MAV_PARAM_EXT_TYPE::UINT8, ext_bytes<uint8_t>(2), 0, 1));

  EXPECT_EQ(
    get_parameter("CAM_MODE").type, rcl_interfaces::msg::ParameterType::PARAMETER_NOT_SET);
  EXPECT_EQ(get_parameter("X_MODE").integer_value, 2);
}

// Set flow: a string goes by PARAM_EXT_SET, the device answers with PARAM_EXT_ACK.
TEST_F(ParamFlowTest, set_extended_string)
{
  using XT = MAV_PARAM_EXT_TYPE;

  inject(fcu_param_ext_value("X_NAME", XT::CUSTOM, ext_text("net"), 0, 1));

  auto set_parameters = client->create_client<rcl_interfaces::srv::SetParameters>(
    "/test_mavros_uas/param/set_parameters");
  ASSERT_TRUE(set_parameters->wait_for_service(5s));
  auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  req->parameters.push_back(rclcpp::Parameter("X_NAME", "other net").to_parameter_msg());
  auto future = set_parameters->async_send_request(req);

  auto sets = wait_requests(PARAM_EXT_SET::MSG_ID, 1);
  ASSERT_EQ(sets.size(), 1u);
  auto pset = decode<PARAM_EXT_SET>(sets.front());
  EXPECT_EQ(mavlink::to_string(pset.param_id), "X_NAME");
  EXPECT_EQ(pset.param_type, enum_value(XT::CUSTOM));
  EXPECT_EQ(pset.param_value, ext_text("other net"));
  EXPECT_EQ(pset.target_system, 1);
  EXPECT_EQ(pset.target_component, 1);
  EXPECT_EQ(wait_requests(PARAM_SET::MSG_ID, 0).size(), 0u);

  // the device may change the value
  inject(fcu_param_ext_ack("X_NAME", XT::CUSTOM, ext_text("other"), PARAM_ACK::ACCEPTED));

  ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
  auto res = future.get();
  ASSERT_NE(res, nullptr);
  ASSERT_EQ(res->results.size(), 1u);
  EXPECT_TRUE(res->results[0].successful);
  EXPECT_EQ(get_parameter("X_NAME").string_value, "other");
  EXPECT_EQ(wait_requests(PARAM_EXT_SET::MSG_ID, 0).size(), 1u);
}

// Set flow: the value is sent in the type of the parameter, if it fits.
TEST_F(ParamFlowTest, set_extended_checks_the_value)
{
  using XT = MAV_PARAM_EXT_TYPE;

  inject(fcu_param_ext_value("X_MODE", XT::UINT8, ext_bytes<uint8_t>(1), 0, 1));

  auto set_parameters = client->create_client<rcl_interfaces::srv::SetParameters>(
    "/test_mavros_uas/param/set_parameters");
  ASSERT_TRUE(set_parameters->wait_for_service(5s));

  auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  req->parameters.push_back(rclcpp::Parameter("X_MODE", 256).to_parameter_msg());
  req->parameters.push_back(rclcpp::Parameter("X_MODE", "two").to_parameter_msg());
  auto res = call_service(set_parameters, req, 5s);
  ASSERT_NE(res, nullptr);
  ASSERT_EQ(res->results.size(), 2u);
  EXPECT_FALSE(res->results[0].successful);
  EXPECT_EQ(res->results[0].reason, "Value does not fit to PARAM_EXT type UINT8");
  EXPECT_FALSE(res->results[1].successful);
  EXPECT_EQ(res->results[1].reason, "string value can not be sent as PARAM_EXT type UINT8");
  EXPECT_EQ(wait_requests(PARAM_EXT_SET::MSG_ID, 0).size(), 0u);

  req->parameters.clear();
  req->parameters.push_back(rclcpp::Parameter("X_MODE", 2).to_parameter_msg());
  auto future = set_parameters->async_send_request(req);
  auto sets = wait_requests(PARAM_EXT_SET::MSG_ID, 1);
  ASSERT_EQ(sets.size(), 1u);
  auto pset = decode<PARAM_EXT_SET>(sets.front());
  EXPECT_EQ(pset.param_type, enum_value(XT::UINT8));
  EXPECT_EQ(pset.param_value, ext_bytes<uint8_t>(2));
  inject(fcu_param_ext_ack("X_MODE", XT::UINT8, ext_bytes<uint8_t>(2), PARAM_ACK::ACCEPTED));

  ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
  EXPECT_TRUE(future.get()->results.at(0).successful);
  EXPECT_EQ(get_parameter("X_MODE").integer_value, 2);
}

// Set flow: the device rejects the value and reports the current one.
TEST_F(ParamFlowTest, set_extended_rejected)
{
  using XT = MAV_PARAM_EXT_TYPE;

  inject(fcu_param_ext_value("X_MODE", XT::UINT8, ext_bytes<uint8_t>(1), 0, 1));

  auto set_parameters = client->create_client<rcl_interfaces::srv::SetParameters>(
    "/test_mavros_uas/param/set_parameters");
  ASSERT_TRUE(set_parameters->wait_for_service(5s));
  auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  req->parameters.push_back(rclcpp::Parameter("X_MODE", 9).to_parameter_msg());
  auto future = set_parameters->async_send_request(req);
  ASSERT_EQ(wait_requests(PARAM_EXT_SET::MSG_ID, 1).size(), 1u);

  inject(
    fcu_param_ext_ack("X_MODE", XT::UINT8, ext_bytes<uint8_t>(1), PARAM_ACK::VALUE_UNSUPPORTED));

  ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
  auto res = future.get();
  ASSERT_NE(res, nullptr);
  ASSERT_EQ(res->results.size(), 1u);
  EXPECT_FALSE(res->results[0].successful);
  EXPECT_EQ(res->results[0].reason, "Device does not support that value");
  EXPECT_EQ(get_parameter("X_MODE").integer_value, 1);
  // a final answer: no resend
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(wait_requests(PARAM_EXT_SET::MSG_ID, 0).size(), 1u);
}

// Set flow: PARAM_ACK_IN_PROGRESS stops resends, the final ack completes the set.
TEST_F(ParamFlowTest, set_extended_in_progress)
{
  using XT = MAV_PARAM_EXT_TYPE;

  plugin->get_node()->set_parameter(rclcpp::Parameter("param_set_timeout", 0.2));
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_retries", 5));
  inject(fcu_param_ext_value("X_NAME", XT::CUSTOM, ext_text("net"), 0, 1));

  auto set_client = client->create_client<ParamSetV2>("/test_mavros_uas/param/set");
  ASSERT_TRUE(set_client->wait_for_service(5s));
  auto req = std::make_shared<ParamSetV2::Request>();
  req->param_id = "X_NAME";
  req->value.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
  req->value.string_value = "other";
  auto future = set_client->async_send_request(req);
  ASSERT_EQ(wait_requests(PARAM_EXT_SET::MSG_ID, 1).size(), 1u);

  inject(fcu_param_ext_ack("X_NAME", XT::CUSTOM, ext_text("net"), PARAM_ACK::IN_PROGRESS));
  // longer than two timeouts
  EXPECT_EQ(future.wait_for(500ms), std::future_status::timeout);
  EXPECT_EQ(wait_requests(PARAM_EXT_SET::MSG_ID, 0).size(), 1u);

  inject(fcu_param_ext_ack("X_NAME", XT::CUSTOM, ext_text("other"), PARAM_ACK::ACCEPTED));
  ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
  auto res = future.get();
  ASSERT_NE(res, nullptr);
  EXPECT_TRUE(res->success);
  EXPECT_EQ(res->value.string_value, "other");
  EXPECT_EQ(get_parameter("X_NAME").string_value, "other");
}

// Set flow: no answer to PARAM_EXT_SET.
TEST_F(ParamFlowTest, set_extended_timeout)
{
  inject(fcu_param_ext_value("X_NAME", MAV_PARAM_EXT_TYPE::CUSTOM, ext_text("net"), 0, 1));

  auto set_client = client->create_client<ParamSetV2>("/test_mavros_uas/param/set");
  ASSERT_TRUE(set_client->wait_for_service(5s));
  auto req = std::make_shared<ParamSetV2::Request>();
  req->param_id = "X_NAME";
  req->value.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
  req->value.string_value = "other";
  auto res = call_service(set_client, req, 10s);

  ASSERT_NE(res, nullptr);
  EXPECT_FALSE(res->success);
  // initial send + param_retries(1) resend
  EXPECT_EQ(wait_requests(PARAM_EXT_SET::MSG_ID, 0).size(), 2u);
  EXPECT_EQ(get_parameter("X_NAME").string_value, "net");
}

// Set flow: a value that only the extended protocol can carry makes a new
// parameter an extended one.
TEST_F(ParamFlowTest, set_extended_unknown_param)
{
  using XT = MAV_PARAM_EXT_TYPE;

  auto set_client = client->create_client<ParamSetV2>("/test_mavros_uas/param/set");
  ASSERT_TRUE(set_client->wait_for_service(5s));
  auto req = std::make_shared<ParamSetV2::Request>();
  req->param_id = "X_NEW";
  req->force_set = true;
  req->value.type = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
  req->value.string_value = "text";
  auto future = set_client->async_send_request(req);

  auto sets = wait_requests(PARAM_EXT_SET::MSG_ID, 1);
  ASSERT_EQ(sets.size(), 1u);
  EXPECT_EQ(decode<PARAM_EXT_SET>(sets.front()).param_type, enum_value(XT::CUSTOM));

  // a rejected set does not make the parameter known
  inject(fcu_param_ext_ack("X_NEW", XT::CUSTOM, ext_text(""), PARAM_ACK::FAILED));
  ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
  EXPECT_FALSE(future.get()->success);
  EXPECT_EQ(get_parameter("X_NEW").type, rcl_interfaces::msg::ParameterType::PARAMETER_NOT_SET);

  future = set_client->async_send_request(req);
  ASSERT_EQ(wait_requests(PARAM_EXT_SET::MSG_ID, 2).size(), 2u);
  inject(fcu_param_ext_ack("X_NEW", XT::CUSTOM, ext_text("text"), PARAM_ACK::ACCEPTED));
  ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
  EXPECT_TRUE(future.get()->success);
  EXPECT_EQ(get_parameter("X_NEW").string_value, "text");
}

// A string can not go to a parameter of the classic protocol.
TEST_F(ParamFlowTest, set_classic_param_rejects_string)
{
  inject(fcu_param_value("A_0", enum_value(MAV_PARAM_TYPE::REAL32), 1.0f, 0, 1));

  auto set_parameters = client->create_client<rcl_interfaces::srv::SetParameters>(
    "/test_mavros_uas/param/set_parameters");
  ASSERT_TRUE(set_parameters->wait_for_service(5s));
  auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  req->parameters.push_back(rclcpp::Parameter("A_0", "text").to_parameter_msg());
  auto res = call_service(set_parameters, req, 5s);

  ASSERT_NE(res, nullptr);
  ASSERT_EQ(res->results.size(), 1u);
  EXPECT_FALSE(res->results[0].successful);
  EXPECT_EQ(res->results[0].reason, "string value can not be sent by the parameter protocol");
  EXPECT_EQ(wait_requests(PARAM_SET::MSG_ID, 0).size(), 0u);
  EXPECT_EQ(wait_requests(PARAM_EXT_SET::MSG_ID, 0).size(), 0u);
}

// Encoding of the values comes from the capability flags of the device,
// and from its type if it sets none of them.
TEST_F(ParamFlowTest, encoding_by_capability_flags)
{
  using mavlink::minimal::MAV_AUTOPILOT;
  using mavros::uas::MAV_CAP;

  const int int32 = enum_value(MAV_PARAM_TYPE::INT32);
  auto set_client = client->create_client<ParamSetV2>("/test_mavros_uas/param/set");
  ASSERT_TRUE(set_client->wait_for_service(5s));

  // 42 goes as 42.0f by C-cast, and as the bytes of the integer else
  auto check = [&](const std::string & id, bool c_cast) {
      const float wire = c_cast ? 42.0f : union_float_from_int(int32, 42);

      {
        std::lock_guard<std::mutex> lock(requests_mutex);
        out->clear();
      }
      auto req = std::make_shared<ParamSetV2::Request>();
      req->param_id = id;
      req->force_set = true;
      req->value.type = rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER;
      req->value.integer_value = 42;
      auto future = set_client->async_send_request(req);

      auto sets = wait_requests(PARAM_SET::MSG_ID, 1);
      ASSERT_EQ(sets.size(), 1u) << id;
      EXPECT_EQ(decode<PARAM_SET>(sets.front()).param_value, wire) << id;

      inject(fcu_param_value(id, int32, wire, 0, 1));
      ASSERT_EQ(future.wait_for(5s), std::future_status::ready) << id;
      EXPECT_TRUE(future.get()->success) << id;
      EXPECT_EQ(get_parameter(id).integer_value, 42) << id;
    };

  // no flag: by the type of the autopilot
  set_autopilot(MAV_AUTOPILOT::PX4);
  check("PX4", false);
  set_autopilot(MAV_AUTOPILOT::ARDUPILOTMEGA);
  check("APM", true);

  // the flag wins
  uas->update_capabilities(true, enum_value(MAV_CAP::PARAM_ENCODE_BYTEWISE));
  check("APM_BYTEWISE", false);
  set_autopilot(MAV_AUTOPILOT::PX4);
  uas->update_capabilities(true, enum_value(MAV_CAP::PARAM_ENCODE_C_CAST));
  check("PX4_C_CAST", true);
  set_autopilot(MAV_AUTOPILOT::GENERIC);
  check("GENERIC_C_CAST", true);

  // both flags say nothing
  uas->update_capabilities(
    true, enum_value(MAV_CAP::PARAM_ENCODE_C_CAST) | enum_value(MAV_CAP::PARAM_ENCODE_BYTEWISE));
  check("GENERIC_BOTH", false);
  set_autopilot(MAV_AUTOPILOT::ARDUPILOTMEGA);
  check("APM_BOTH", true);
}

// Set flow: PARAM_ERROR fails the set at once, with its reason.
TEST_F(ParamFlowTest, set_param_error)
{
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_set_timeout", 5.0));
  inject(fcu_param_value("A_0", enum_value(MAV_PARAM_TYPE::REAL32), 1.0f, 0, 1));

  auto set_parameters = client->create_client<rcl_interfaces::srv::SetParameters>(
    "/test_mavros_uas/param/set_parameters");
  ASSERT_TRUE(set_parameters->wait_for_service(5s));
  auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
  req->parameters.push_back(rclcpp::Parameter("A_0", 2.0).to_parameter_msg());
  auto future = set_parameters->async_send_request(req);
  ASSERT_EQ(wait_requests(PARAM_SET::MSG_ID, 1).size(), 1u);

  // errors of other parameters and for other systems are not ours
  inject(fcu_param_error("A_1", -1, MAV_PARAM_ERROR::READ_ONLY, uas->get_system_id()));
  inject(fcu_param_error("A_0", -1, MAV_PARAM_ERROR::READ_ONLY, uas->get_system_id() + 1));
  EXPECT_EQ(future.wait_for(200ms), std::future_status::timeout);

  inject(fcu_param_error("A_0", -1, MAV_PARAM_ERROR::READ_ONLY, uas->get_system_id()));
  // much sooner than the timeout
  ASSERT_EQ(future.wait_for(2s), std::future_status::ready);
  auto res = future.get();
  ASSERT_NE(res, nullptr);
  ASSERT_EQ(res->results.size(), 1u);
  EXPECT_FALSE(res->results[0].successful);
  EXPECT_EQ(res->results[0].reason, "Parameter is read-only");
  EXPECT_EQ(wait_requests(PARAM_SET::MSG_ID, 0).size(), 1u);
  EXPECT_DOUBLE_EQ(get_parameter("A_0").double_value, 1.0);
}

// Pull: PARAM_ERROR for the requested index moves to the next one without retries.
TEST_F(ParamFlowTest, pull_param_error_skips_index)
{
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_ext", false));
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_set_timeout", 0.3));
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_list_timeout", 10.0));
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_retries", 20));

  auto pull_client = client->create_client<ParamPull>("/test_mavros_uas/param/pull");
  ASSERT_TRUE(pull_client->wait_for_service(5s));
  auto future = pull_client->async_send_request(std::make_shared<ParamPull::Request>());
  ASSERT_EQ(wait_requests(PARAM_REQUEST_LIST::MSG_ID, 1).size(), 1u);

  inject(fcu_param_value("A_0", enum_value(MAV_PARAM_TYPE::REAL32), 10.0f, 0, 3));
  auto reads = wait_requests(PARAM_REQUEST_READ::MSG_ID, 1);
  ASSERT_EQ(reads.size(), 1u);
  EXPECT_EQ(decode<PARAM_REQUEST_READ>(reads.front()).param_index, 1);

  // an error of another index changes nothing
  inject(fcu_param_error("", 2, MAV_PARAM_ERROR::READ_FAIL, uas->get_system_id()));
  inject(fcu_param_error("", 1, MAV_PARAM_ERROR::READ_FAIL, uas->get_system_id()));
  reads = wait_requests(PARAM_REQUEST_READ::MSG_ID, 2, 250ms);
  ASSERT_EQ(reads.size(), 2u);
  EXPECT_EQ(decode<PARAM_REQUEST_READ>(reads.back()).param_index, 2);

  inject(fcu_param_value("A_2", enum_value(MAV_PARAM_TYPE::REAL32), 30.0f, 2, 3));
  // 20 retries of 0.3 s would take longer
  ASSERT_EQ(future.wait_for(2s), std::future_status::ready);
  auto res = future.get();
  ASSERT_NE(res, nullptr);
  EXPECT_TRUE(res->success);
  EXPECT_EQ(res->param_received, 2u);
}

// Pull: param_list_timeout is the time without a new parameter, not the time of the whole list.
TEST_F(ParamFlowTest, pull_waits_while_the_list_goes_on)
{
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_ext", false));
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_set_timeout", 1.0));
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_list_timeout", 0.5));

  auto pull_client = client->create_client<ParamPull>("/test_mavros_uas/param/pull");
  ASSERT_TRUE(pull_client->wait_for_service(5s));
  auto future = pull_client->async_send_request(std::make_shared<ParamPull::Request>());
  ASSERT_EQ(wait_requests(PARAM_REQUEST_LIST::MSG_ID, 1).size(), 1u);

  // a slow link: 1.5 s for the list
  for (uint16_t idx = 0; idx < 5; idx++) {
    std::this_thread::sleep_for(300ms);
    inject(
      fcu_param_value("A_" + std::to_string(idx), enum_value(MAV_PARAM_TYPE::REAL32), 1.0f, idx,
          5));
  }

  ASSERT_EQ(future.wait_for(2s), std::future_status::ready);
  auto res = future.get();
  ASSERT_NE(res, nullptr);
  EXPECT_TRUE(res->success);
  EXPECT_EQ(res->param_received, 5u);
}

// Paced pull: parameters are read one by one, a few requests at a time, without the list request.
TEST_F(ParamFlowTest, paced_pull)
{
  const uint16_t count = 12;
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_ext", false));
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_set_timeout", 1.0));
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_list_timeout", 3.0));
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_pull_interval", 0.01));

  auto value = [&](uint16_t idx) {
      return fcu_param_value(
        "A_" + std::to_string(idx), enum_value(MAV_PARAM_TYPE::REAL32), 1.0f * idx, idx, count);
    };

  auto pull_client = client->create_client<ParamPull>("/test_mavros_uas/param/pull");
  ASSERT_TRUE(pull_client->wait_for_service(5s));
  auto future = pull_client->async_send_request(std::make_shared<ParamPull::Request>());

  // the first one tells how many there are
  auto reads = wait_requests(PARAM_REQUEST_READ::MSG_ID, 1);
  ASSERT_EQ(reads.size(), 1u);
  EXPECT_EQ(decode<PARAM_REQUEST_READ>(reads.front()).param_index, 0);
  inject(value(0));

  // four requests wait for their answers, the fifth is not sent
  ASSERT_EQ(wait_requests(PARAM_REQUEST_READ::MSG_ID, 5).size(), 5u);
  EXPECT_EQ(wait_requests(PARAM_REQUEST_READ::MSG_ID, 6, 200ms).size(), 5u);

  for (uint16_t idx = 1; idx < count; idx++) {
    reads = wait_requests(PARAM_REQUEST_READ::MSG_ID, idx + 1u);
    ASSERT_GT(reads.size(), idx);
    EXPECT_EQ(decode<PARAM_REQUEST_READ>(reads[idx]).param_index, idx);
    inject(value(idx));
  }

  ASSERT_EQ(future.wait_for(2s), std::future_status::ready);
  auto res = future.get();
  ASSERT_NE(res, nullptr);
  EXPECT_TRUE(res->success);
  EXPECT_EQ(res->param_received, count);
  EXPECT_EQ(wait_requests(PARAM_REQUEST_READ::MSG_ID, 0).size(), count);
  EXPECT_EQ(wait_requests(PARAM_REQUEST_LIST::MSG_ID, 0).size(), 0u);
  EXPECT_DOUBLE_EQ(get_parameter("A_7").double_value, 7.0);
}

// Paced pull: an index without an answer is requested again after the last one.
TEST_F(ParamFlowTest, paced_pull_lost_answer)
{
  const uint16_t count = 6, lost = 2;
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_ext", false));
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_set_timeout", 0.3));
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_list_timeout", 3.0));
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_retries", 3));
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_pull_interval", 0.01));

  auto value = [&](uint16_t idx) {
      return fcu_param_value(
        "A_" + std::to_string(idx), enum_value(MAV_PARAM_TYPE::REAL32), 1.0f * idx, idx, count);
    };
  auto requests_of = [&](uint16_t idx) {
      size_t n = 0;
      for (const auto & msg : wait_requests(PARAM_REQUEST_READ::MSG_ID, 0)) {
        n += decode<PARAM_REQUEST_READ>(msg).param_index == idx ? 1 : 0;
      }
      return n;
    };

  auto pull_client = client->create_client<ParamPull>("/test_mavros_uas/param/pull");
  ASSERT_TRUE(pull_client->wait_for_service(5s));
  auto future = pull_client->async_send_request(std::make_shared<ParamPull::Request>());

  ASSERT_EQ(wait_requests(PARAM_REQUEST_READ::MSG_ID, 1).size(), 1u);
  inject(value(0));
  for (uint16_t idx = 1; idx < count; idx++) {
    ASSERT_GT(wait_requests(PARAM_REQUEST_READ::MSG_ID, idx + 1u).size(), idx);
    if (idx != lost) {
      inject(value(idx));
    }
  }
  EXPECT_EQ(requests_of(lost), 1u);
  EXPECT_EQ(future.wait_for(100ms), std::future_status::timeout);

  // all are requested, the lost one again after the timeout
  ASSERT_EQ(wait_requests(PARAM_REQUEST_READ::MSG_ID, count + 1u, 2s).size(), count + 1u);
  EXPECT_EQ(requests_of(lost), 2u);
  inject(value(lost));

  ASSERT_EQ(future.wait_for(2s), std::future_status::ready);
  auto res = future.get();
  ASSERT_NE(res, nullptr);
  EXPECT_TRUE(res->success);
  EXPECT_EQ(res->param_received, count);
  EXPECT_EQ(wait_requests(PARAM_REQUEST_LIST::MSG_ID, 0).size(), 0u);
}

// Paced pull: a device that does not answer fails the pull, as with the list request.
TEST_F(ParamFlowTest, paced_pull_no_answer)
{
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_ext", false));
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_pull_interval", 0.01));

  auto pull_client = client->create_client<ParamPull>("/test_mavros_uas/param/pull");
  ASSERT_TRUE(pull_client->wait_for_service(5s));
  auto future = pull_client->async_send_request(std::make_shared<ParamPull::Request>());

  ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
  auto res = future.get();
  ASSERT_NE(res, nullptr);
  EXPECT_FALSE(res->success);
  // the request and its retry
  EXPECT_EQ(wait_requests(PARAM_REQUEST_READ::MSG_ID, 0).size(), 2u);
  EXPECT_EQ(wait_requests(PARAM_REQUEST_LIST::MSG_ID, 0).size(), 0u);
}

// param_auto_pull: no pull after the connection.
TEST_F(ParamFlowTest, auto_pull_disabled)
{
  plugin->get_node()->set_parameter(rclcpp::Parameter("param_auto_pull", false));

  uas->update_connection_status(true);
  // the pull is scheduled 10 s after the connection
  std::this_thread::sleep_for(11s);

  EXPECT_EQ(wait_requests(PARAM_REQUEST_LIST::MSG_ID, 0).size(), 0u);
  EXPECT_EQ(wait_requests(PARAM_REQUEST_READ::MSG_ID, 0).size(), 0u);
}

}   // namespace uas
}   // namespace mavros

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  mavros::uas::TestUAS::Init();
  int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
