/*
 * Copyright 2013,2014,2015,2016,2021 Vladimir Ermakov.
 *
 * This file is part of the mavros package and subject to the license terms
 * in the top-level LICENSE file of the mavros repository.
 * https://github.com/mavlink/mavros/tree/master/LICENSE.md
 */
/**
 * @brief MAVROS UAS Node class
 * @file mavros_uas.cpp
 * @author Vladimir Ermakov <vooon341@gmail.com>
 */

#include <fnmatch.h>
#include <cmath>
#include <cstring>
#include <string>
#include <stdexcept>
#include <vector>
#include <Eigen/Eigen>  // NOLINT

#include "rcpputils/asserts.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "mavros/mavros_uas.hpp"
#include "mavros/qos.hpp"
#include "mavros/utils.hpp"

using namespace mavros;                 // NOLINT
using namespace mavros::uas;            // NOLINT
using namespace std::chrono_literals;   // NOLINT
using mavconn::MAVConnInterface;
using mavconn::Framing;
using mavlink::mavlink_message_t;
using plugin::Plugin;
using plugin::PluginFactory;
using utils::enum_value;

static bool pattern_match(const std::string & pattern, const std::string & pl_name);

UAS::UAS(
  const rclcpp::NodeOptions & options_,
  const std::string & name_,
  const std::string & uas_url_, uint8_t target_system_,
  uint8_t target_component_)
: rclcpp::Node(name_, options_ /* rclcpp::NodeOptions(options_).use_intra_process_comms(true) */),
  diagnostic_updater(this, 1.0),
  data(),
  tf2_buffer(get_clock(), tf2::Duration(tf2::BUFFER_CORE_DEFAULT_CACHE_TIME)),
#ifdef USE_OLD_TF2_ROS
  tf2_broadcaster(this),
  tf2_static_broadcaster(this),
#else
  // tf2_ros >= Iron removed/deprecated the NodeT constructor; pass the node
  // via the NodeInterfaces aggregate so it builds on Rolling/Lyrical/Kilted/Jazzy.
  tf2_broadcaster(*this),
  tf2_static_broadcaster(*this),
#endif
  source_system(target_system_),
  source_component(MAV_COMP_ID_ONBOARD_COMPUTER),
  target_system(target_system_),
  target_component(target_component_),
  uas_url(uas_url_),
  base_link_frame_id("base_link"),
  odom_frame_id("odom"),
  map_frame_id("map"),
  rt_sched_fifo_priority(0),
  tf_static_only(false),
  plugin_factory_loader("mavros", "mavros::plugin::PluginFactory"),
  loaded_plugins{},
  plugin_subscriptions{},
  type(enum_value(MAV_TYPE::GENERIC)),
  autopilot(enum_value(MAV_AUTOPILOT::GENERIC)),
  base_mode(0),
  fcu_caps_known(false),
  fcu_capabilities(0),
  connected(false),
  time_offset(0),
  tsync_mode(timesync_mode::NONE),
  mavlink_status({})
{
  // XXX TODO(vooon): should i use LifecycleNode?

  set_parameters_handle_ptr =
    this->add_on_set_parameters_callback(
    std::bind(
      &UAS::on_set_parameters_cb, this,
      std::placeholders::_1));

  this->declare_parameter("uas_url", uas_url);
  this->declare_parameter("fcu_protocol", "v2.0");
  this->declare_parameter("system_id", source_system);
  this->declare_parameter("component_id", source_component);
  this->declare_parameter("target_system_id", target_system);
  this->declare_parameter("target_component_id", target_component);
  this->declare_parameter("plugin_allowlist", plugin_allowlist);
  this->declare_parameter("plugin_denylist", plugin_denylist);
  this->declare_parameter("base_link_frame_id", base_link_frame_id);
  this->declare_parameter("odom_frame_id", odom_frame_id);
  this->declare_parameter("map_frame_id", map_frame_id);

  rcl_interfaces::msg::ParameterDescriptor rt_desc;
  rt_desc.description = "SCHED_FIFO priority for the UAS executor threads, 0 disables";
  rt_desc.read_only = true;
  this->declare_parameter("rt_sched_fifo_priority", rt_sched_fifo_priority, rt_desc);

  rcl_interfaces::msg::ParameterDescriptor tf_static_only_desc;
  tf_static_only_desc.description =
    "Fill the tf2 buffer only from /tf_static, without a listener node and thread";
  tf_static_only_desc.read_only = true;
  tf_static_only = this->declare_parameter("tf.static_only", tf_static_only, tf_static_only_desc);
  setup_tf_listener();

  // NOTE(vooon): we couldn't add_plugin() in constructor because it needs shared_from_this()
  startup_delay_timer = this->create_wall_timer(
    10ms, [this]() {
      const auto context = get_node_base_interface()->get_context();
      if (!rclcpp::ok(context)) {
        return;
      }
      startup_delay_timer->cancel();
      try {
        startup();
      } catch (const std::runtime_error &) {
        // ROS service/timer creation may report shutdown through RCLError or
        // wrapped runtime errors. Preserve every error while ROS is still valid.
        if (rclcpp::ok(context)) {
          throw;
        }
      }
    });
}

void UAS::setup_tf_listener()
{
  if (!tf_static_only) {
    tf2_listener = std::make_unique<tf2_ros::TransformListener>(tf2_buffer, true);
    return;
  }

  // /tf_static only. Received by this node instead of a TransformListener, which would add its own
  // node and thread, and whose static_only option is not available on all distros.
  //
  // Lookups with a timeout need another thread that fills the buffer (TF2ListenerMixin does not
  // wait in this mode). The subscription below has its own callback group, so it is not blocked by
  // the MAVLink handlers, which run on this node. A timeout lookup inside a MAVLink handler still
  // waits the whole timeout when this node's executor is single-threaded, see docs/nodes.md.
  tf2_buffer.setUsingDedicatedThread(true);
  tf2_static_cbg = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  // transient_local: no intra-process (Humble rejects it)
  auto sub_opts = NonIntraProcessSubscriptionOptions();
  sub_opts.callback_group = tf2_static_cbg;
  // the QoS overrides TransformListener allows for /tf_static
  sub_opts.qos_overriding_options = rclcpp::QosOverridingOptions{
    rclcpp::QosPolicyKind::Depth,
    rclcpp::QosPolicyKind::History,
    rclcpp::QosPolicyKind::Reliability};

  tf2_static_sub = this->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf_static", tf2_ros::StaticListenerQoS(),
    [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {
      // setTransform() logs the transforms it rejects; as in tf2_ros::TransformListener, a
      // subscription does not know the publisher
      for (const auto & transform : msg->transforms) {
        tf2_buffer.setTransform(transform, "Authority undetectable", true);
      }
    },
    sub_opts);
}

void UAS::startup()
{
  std::string fcu_protocol;
  int tgt_system = 0, tgt_component = 0;
  this->get_parameter("uas_url", uas_url);
  this->get_parameter("fcu_protocol", fcu_protocol);
  this->get_parameter("system_id", source_system);
  this->get_parameter("component_id", source_component);
  this->get_parameter("target_system_id", tgt_system);
  this->get_parameter("target_component_id", tgt_component);
  this->get_parameter("plugin_allowlist", plugin_allowlist);
  this->get_parameter("plugin_denylist", plugin_denylist);
  this->get_parameter("base_link_frame_id", base_link_frame_id);
  this->get_parameter("odom_frame_id", odom_frame_id);
  this->get_parameter("map_frame_id", map_frame_id);
  this->get_parameter("rt_sched_fifo_priority", rt_sched_fifo_priority);

  exec_spin_thd = thread_ptr(
    new std::thread(
      [this]() {
        utils::set_this_thread_name("uas-exec/%d.%d", source_system, source_component);
        auto lg = this->get_logger();
        // Executor worker threads inherit the policy of this thread.
        if (rt_sched_fifo_priority > 0) {
          int ret = mavconn::utils::set_this_thread_sched_fifo(rt_sched_fifo_priority);
          if (ret != 0) {
            RCLCPP_WARN(
              lg, "uas-exec: SCHED_FIFO priority %d failed: %s",
              rt_sched_fifo_priority, std::strerror(ret));
          }
        }

        RCLCPP_INFO(
          lg, "UAS Executor started, threads: %zu",
          this->exec.get_number_of_threads());
        this->exec.spin();
        RCLCPP_WARN(lg, "UAS Executor terminated");
      }),
    [this](std::thread * t) {
      this->exec.cancel();
      if (t->joinable()) {
        t->join();
      }
      delete t;
    });

  // setup diag
  diagnostic_updater.setHardwareID(utils::format("uas://%s", uas_url.c_str()));
  diagnostic_updater.add("MAVROS UAS", this, &UAS::diag_run);

  // setup uas link
  if (fcu_protocol == "v1.0") {
    set_protocol_version(mavconn::Protocol::V10);
  } else if (fcu_protocol == "v2.0") {
    set_protocol_version(mavconn::Protocol::V20);
  } else {
    RCLCPP_WARN(
      get_logger(),
      "Unknown FCU protocol: \"%s\", should be: \"v1.0\" or \"v2.0\". Used default v2.0.",
      fcu_protocol.c_str());
    set_protocol_version(mavconn::Protocol::V20);
  }

  // setup source and target
  set_tgt(tgt_system, tgt_component);

  add_connection_change_handler(
    std::bind(
      &UAS::log_connect_change, this,
      std::placeholders::_1));

  // prepare plugin lists
  // issue #257 2: assume that all plugins blacklisted
  if (plugin_denylist.empty() && !plugin_allowlist.empty()) {
    plugin_denylist.emplace_back("*");
  }

  const auto declared_plugins = plugin_factory_loader.getDeclaredClasses();
  const auto warn_unmatched_plugin_patterns =
    [this, &declared_plugins](
    const StrV & patterns,
    const std::string & parameter_name)
    {
      for (auto & pattern : patterns) {
        bool matched = false;

        for (auto & plugin : declared_plugins) {
          if (pattern_match(pattern, plugin)) {
            matched = true;
            break;
          }
        }

        if (!matched) {
          RCLCPP_WARN(
          get_logger(),
          "%s pattern '%s' does not match any declared plugin",
          parameter_name.c_str(), pattern.c_str());
        }
      }
    };

  warn_unmatched_plugin_patterns(plugin_allowlist, "plugin_allowlist");
  warn_unmatched_plugin_patterns(plugin_denylist, "plugin_denylist");

  for (auto & name : declared_plugins) {
    add_plugin(name);
  }

  connect_to_router();

  // Publish helper TFs used for frame transformation in the odometry plugin
  setup_static_tf();

  std::stringstream ss;
  for (auto & s : mavconn::MAVConnInterface::get_known_dialects()) {
    ss << " " << s;
  }

  RCLCPP_INFO(
    get_logger(), "Built-in SIMD instructions: %s",
    Eigen::SimdInstructionSetsInUse());
  RCLCPP_INFO(get_logger(), "Built-in MAVLink package version: %s", mavlink::version);
  RCLCPP_INFO(get_logger(), "Known MAVLink dialects:%s", ss.str().c_str());
  RCLCPP_INFO(
    get_logger(), "MAVROS UAS via %s started. MY ID %u.%u, TARGET ID %u.%u",
    uas_url.c_str(),
    source_system, source_component,
    target_system, target_component);
}

UAS::~UAS()
{
  // Stop the executor before plugin nodes and subscriptions begin tearing down.
  exec_spin_thd.reset();
}

void UAS::plugin_route(const mavlink_message_t * mmsg, const Framing framing)
{
  auto it = plugin_subscriptions.find(mmsg->msgid);
  if (it == plugin_subscriptions.end()) {
    return;
  }

  // Handlers are fed with data from the link, which may be malformed or hostile.
  // An exception escaping here would unwind into the executor and terminate the
  // whole node, so contain it: one bad message must not stop the others.
  for (auto & info : it->second) {
    try {
      std::get<3>(info)(mmsg, framing);
    } catch (const std::exception & ex) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "UAS: handler for msgid %u threw, message dropped: %s", mmsg->msgid, ex.what());
    } catch (...) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "UAS: handler for msgid %u threw an unknown exception, message dropped", mmsg->msgid);
    }
  }
}

static bool pattern_match(const std::string & pattern, const std::string & pl_name)
{
  int cmp = fnmatch(pattern.c_str(), pl_name.c_str(), FNM_CASEFOLD);
  rcpputils::require_true(
    cmp == 0 || cmp == FNM_NOMATCH,
    "fnmatch(pattern, pl_name, FNM_CASEFOLD) error");

  return cmp == 0;
}

/**
 * @brief Checks that plugin blacklisted
 *
 * Operation algo:
 *
 *  1. if blacklist and whitelist is empty: load all
 *  2. if blacklist is empty and whitelist non empty: assume blacklist is ["*"]
 *  3. if blacklist non empty: usual blacklist behavior
 *  4. if whitelist non empty: override blacklist
 *
 * @note Issue #257.
 */
bool UAS::is_plugin_allowed(
  const std::string & pl_name)
{
  for (auto & bl_pattern : plugin_denylist) {
    if (pattern_match(bl_pattern, pl_name)) {
      for (auto & wl_pattern : plugin_allowlist) {
        if (pattern_match(wl_pattern, pl_name)) {
          return true;
        }
      }

      return false;
    }
  }

  return true;
}

inline bool is_mavlink_message_t(const size_t rt)
{
  static const auto h = typeid(mavlink_message_t).hash_code();
  return h == rt;
}

plugin::Plugin::SharedPtr UAS::create_plugin_instance(const std::string & pl_name)
{
  auto plugin_factory = plugin_factory_loader.createSharedInstance(pl_name);

  return
    plugin_factory->create_plugin_instance(this);
}

void UAS::add_plugin(const std::string & pl_name)
{
  auto lg = get_logger();

  if (!is_plugin_allowed(pl_name)) {
    RCLCPP_INFO_STREAM(lg, "Plugin " << pl_name << " ignored");
    return;
  }

  try {
    auto plugin = create_plugin_instance(pl_name);

    RCLCPP_INFO_STREAM(lg, "Plugin " << pl_name << " created");

    for (auto & info : plugin->get_subscriptions()) {
      auto msgid = std::get<0>(info);
      auto msgname = std::get<1>(info);
      auto type_hash_ = std::get<2>(info);

      std::string log_msgname;

      if (is_mavlink_message_t(type_hash_)) {
        log_msgname = utils::format("MSG-ID (%u) <%zu>", msgid, type_hash_);
      } else {
        log_msgname = utils::format("%s (%u) <%zu>", msgname, msgid, type_hash_);
      }

      RCLCPP_DEBUG_STREAM(lg, "Route " << log_msgname << " to " << pl_name);

      auto it = plugin_subscriptions.find(msgid);
      if (it == plugin_subscriptions.end()) {
        // new entry

        RCLCPP_DEBUG_STREAM(lg, log_msgname << " - new element");
        plugin_subscriptions[msgid] = Plugin::Subscriptions{{info}};
      } else {
        // existing: check handler message type

        bool append_allowed = is_mavlink_message_t(type_hash_);
        if (!append_allowed) {
          append_allowed = true;
          for (auto & e : it->second) {
            auto t2 = std::get<2>(e);
            if (!is_mavlink_message_t(t2) && t2 != type_hash_) {
              RCLCPP_ERROR_STREAM(
                lg,
                log_msgname << " routed to different message type (hash: " << t2 << ")");
              append_allowed = false;
            }
          }
        }

        if (append_allowed) {
          RCLCPP_DEBUG_STREAM(lg, log_msgname << " - emplace");
          it->second.emplace_back(info);
        } else {
          RCLCPP_ERROR_STREAM(
            lg,
            log_msgname << " handler dropped because this ID are used for another message type");
        }
      }
    }

    loaded_plugins.push_back(plugin);

    auto pl_node = plugin->get_node();
    if (pl_node && pl_node.get() != this) {
      RCLCPP_DEBUG_STREAM(lg, "Plugin " << pl_name << " added to executor");
      exec.add_node(pl_node);
    }

    RCLCPP_INFO_STREAM(lg, "Plugin " << pl_name << " initialized");
  } catch (pluginlib::PluginlibException & ex) {
    RCLCPP_ERROR_STREAM(lg, "Plugin " << pl_name << " load exception: " << ex.what());
  }
}

rcl_interfaces::msg::SetParametersResult UAS::on_set_parameters_cb(
  const std::vector<rclcpp::Parameter> & parameters)
{
  auto lg = get_logger();
  rcl_interfaces::msg::SetParametersResult result{};

  RCLCPP_DEBUG(lg, "params callback");

  result.successful = true;
  for (const auto & parameter : parameters) {
    const auto name = parameter.get_name();
    if (true) {
      // XXX TODO
    } else {
      result.successful = false;
      result.reason = "unknown parameter";
    }
  }

  return result;
}

void UAS::connect_to_router()
{
  auto qos = rclcpp::QoS(
    1000).best_effort().durability_volatile();

  this->sink =
    this->create_publisher<mavros_msgs::msg::Mavlink>(
    utils::format(
      "%s/%s", this->uas_url.c_str(),
      "mavlink_sink"), qos);

  this->source = this->create_subscription<mavros_msgs::msg::Mavlink>(
    utils::format("%s/%s", this->uas_url.c_str(), "mavlink_source"), qos,
    std::bind(&UAS::recv_message, this, std::placeholders::_1));
}

void UAS::recv_message(mavros_msgs::msg::Mavlink::UniquePtr rmsg)
{
  mavlink::mavlink_message_t msg;

  // Anyone can publish to mavlink_source, do not let a malformed message
  // (e.g. a partial signature block) take the node down.
  if (!mavros_msgs::mavlink::convert(*rmsg, msg)) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "UAS: malformed Mavlink message from %s dropped", uas_url.c_str());
    return;
  }

  plugin_route(&msg, static_cast<mavconn::Framing>(rmsg->framing_status));
}

void UAS::send_message(const mavlink::Message & obj, const uint8_t src_compid)
{
  mavlink::mavlink_message_t msg;
  mavlink::MsgMap map(msg);

  auto mi = obj.get_message_info();

  obj.serialize(map);
  mavlink::mavlink_finalize_message_buffer(
    &msg, source_system, src_compid, &mavlink_status, mi.min_length, mi.length,
    mi.crc_extra);

  // NOTE(vooon): unique_ptr publish so intra-process subscribers (the router)
  // get the buffer without a copy.
  auto rmsg = std::make_unique<mavros_msgs::msg::Mavlink>();
  auto ok = mavros_msgs::mavlink::convert(msg, *rmsg);

  rmsg->header.stamp = this->now();
  rmsg->header.frame_id = this->get_name();

  if (this->sink && ok) {
    this->sink->publish(std::move(rmsg));
  }
}

void UAS::set_protocol_version(mavconn::Protocol pver)
{
  if (pver == mavconn::Protocol::V10) {
    mavlink_status.flags |= MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
  } else {
    mavlink_status.flags &= ~(MAVLINK_STATUS_FLAG_OUT_MAVLINK1);
  }
}

void UAS::log_connect_change(bool connected)
{
  auto ap = utils::to_string(get_autopilot());

  /* note: sys_status plugin required */
  if (connected) {
    RCLCPP_INFO(get_logger(), "CON: Got HEARTBEAT, connected. FCU: %s", ap.c_str());
  } else {
    RCLCPP_WARN(get_logger(), "CON: Lost connection, HEARTBEAT timed out.");
  }
}

void UAS::diag_run(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  // TODO(vooon): add some fields

  if (connected) {
    stat.summary(0, "connected");
  } else {
    stat.summary(2, "disconnected");
  }
}


#include <rclcpp_components/register_node_macro.hpp>  // NOLINT
RCLCPP_COMPONENTS_REGISTER_NODE(mavros::uas::UAS)
