/*
 * Copyright 2021 Vladimir Ermakov.
 *
 * This file is part of the mavros package and subject to the license terms
 * in the top-level LICENSE file of the mavros repository.
 * https://github.com/mavlink/mavros/tree/master/LICENSE.md
 */
/**
 * @brief MavRos node implementation class
 * @file mavros_router.hpp
 * @author Vladimir Ermakov <vooon341@gmail.com>
 *
 * @addtogroup nodelib
 * @{
 *  @brief MAVROS node implementation
 */

#pragma once

#ifndef MAVROS__MAVROS_ROUTER_HPP_
#define MAVROS__MAVROS_ROUTER_HPP_

#include <array>
#include <cstring>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <shared_mutex>     // NOLINT
#include <utility>
#include <vector>
#include <unordered_map>
#include <Eigen/Eigen>      // NOLINT

#include "mavconn/interface.hpp"
#include "mavconn/io_context_runner.hpp"
#include "mavconn/thread_utils.hpp"
#include "mavconn/mavlink_dialect.hpp"
#include "mavros/utils.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"

#include "mavros_msgs/msg/mavlink.hpp"
#include "mavros_msgs/srv/endpoint_add.hpp"
#include "mavros_msgs/srv/endpoint_del.hpp"

namespace mavros
{
namespace router
{

using id_t = uint32_t;
using addr_t = uint32_t;
using peer_t = mavconn::PeerId;

/**
 * An endpoint may have several peers: clients of a TCP server, remotes of a
 * UDP socket. A remote address (sysid.compid) is remembered together with the
 * peer it was heard from: peer id in the high half of the key, address in the
 * low one. Peer 0 is the endpoint as a whole, so for single-peer endpoints
 * the key is just the address.
 */
constexpr addr_t remote_key(peer_t peer, addr_t addr)
{
  return (static_cast<addr_t>(peer) << 16) | (addr & 0xffff);
}

constexpr addr_t remote_addr(addr_t key)
{
  return key & 0xffff;
}

constexpr peer_t remote_peer(addr_t key)
{
  return static_cast<peer_t>(key >> 16);
}

using mavconn::Framing;
using ::mavlink::mavlink_message_t;
using ::mavlink::msgid_t;

using namespace std::chrono_literals;   // NOLINT

class Router;

/**
 * Endpoint base class
 *
 * Represents one network connection to the Router
 *
 * One endpoint could map to several remote devices,
 * e.g. mesh radio for swarm. It also could have several peers,
 * each with remote devices of its own, e.g. clients of a TCP server.
 */
class Endpoint : public std::enable_shared_from_this<Endpoint>
{
public:
  RCLCPP_SMART_PTR_DEFINITIONS_NOT_COPYABLE(Endpoint)

  enum class Type
  {
    fcu = 0,
    gcs = 1,
    uas = 2,
  };

  Endpoint()
  : parent(nullptr),
    id(0),
    link_type(Type::fcu),
    url{},
    remote_addrs{},
    stale_addrs{}
  {
    const addr_t broadcast_addr = 0x0000;

    // Accept broadcasts by default
    remote_addrs.emplace(broadcast_addr);
  }

  // Non-owning back-reference. Endpoints are owned by Router, which detaches
  // them (close() + parent = nullptr) in its destructor after the shared io
  // thread has been joined, so no endpoint callback can observe a dangling
  // pointer. A plain pointer keeps the per-message path free of atomics: a
  // weak_ptr::lock() here would hit the Router control block from every link
  // thread on every packet.
  Router * parent;

  uint32_t id;                           // id of the endpoint
  Type link_type;                        // class of the endpoint
  std::string url;                       // url to open that endpoint
  std::shared_mutex remote_addrs_mutex;  // guards remote_addrs and stale_addrs
  std::set<addr_t> remote_addrs;         // remotes that we heard there, see remote_key()
  std::set<addr_t> stale_addrs;          // temporary storage for stale remote addrs

  // Lock-free filter in front of remote_addrs for the receive path: a slot
  // holds (source key, epoch) of a message that already went through the
  // locked update. The same source seen again in the same epoch has nothing
  // to update, which is the case for nearly every message.
  // The epoch changes whenever an address may have been removed or marked
  // stale, which makes every slot miss once.
  static constexpr size_t SEEN_SLOTS = 64;
  std::array<std::atomic<uint64_t>, SEEN_SLOTS> seen_cache {};
  std::atomic<uint32_t> seen_epoch {1};

  //! Call with remote_addrs_mutex held, after removing or staling addresses.
  void invalidate_seen()
  {
    seen_epoch.fetch_add(1, std::memory_order_release);
  }

  // "ep:<id>" string used as the Mavlink message frame_id in the hot path.
  // Computed once via set_id() before the endpoint is published to the
  // router, so this is a plain string read with no locking.
  const std::string & frame_id() const
  {
    return frame_id_str_;
  }

  // Set the endpoint id and memoize its frame_id string.
  void set_id(id_t id_)
  {
    id = id_;
    frame_id_str_ = mavconn::utils::format("ep:%d", id_);
  }

  virtual bool is_open() = 0;
  virtual std::pair<bool, std::string> open() = 0;
  virtual void close() = 0;

  /**
   * @param[in] peer  the peer to send to, 0 for all peers of the endpoint
   */
  virtual void send_message(
    const mavlink_message_t * msg, const Framing framing = Framing::ok,
    const std::string & from_frame_id = "", peer_t peer = 0) = 0;
  /**
   * @param[in] peer  the peer the message came from
   */
  virtual void recv_message(
    const mavlink_message_t * msg, const Framing framing = Framing::ok,
    peer_t peer = 0);

  //! True if this endpoint's link has MAVLink v2 signing configured.
  virtual bool has_signing_enabled()
  {
    return false;
  }

  /**
   * The object send_message_via() sends through (the link, the publisher).
   *
   * It is taken when the route index is built and travels with the index, so
   * that the routing threads never read the endpoint's own pointer, which
   * open() and close() change on another thread. A change of it has to be
   * followed by routes_changed().
   */
  virtual std::shared_ptr<void> tx_handle()
  {
    return nullptr;
  }

  //! send_message() for the router, with the handle from the route index.
  virtual void send_message_via(
    const std::shared_ptr<void> & handle [[maybe_unused]],
    const mavlink_message_t * msg, const Framing framing,
    const std::string & from_frame_id, peer_t peer)
  {
    send_message(msg, framing, from_frame_id, peer);
  }

  //! A peer is gone: forget what was heard from it.
  void peer_closed(peer_t peer);
  //! The link was closed or opened anew: peer ids of the old one mean nothing now.
  void forget_peers();
  //! Called after each stale address sweep, to let go of peers nobody talks through.
  virtual void drop_idle_peers() {}

  virtual std::string diag_name();
  virtual void diag_run(diagnostic_updater::DiagnosticStatusWrapper & stat) = 0;

protected:
  //! Guards the pointer behind tx_handle().
  std::mutex tx_mutex;
  //! Tell the router to build the route index anew.
  void routes_changed();

private:
  std::string frame_id_str_;
};

/**
 * Router class implements MAVROS Router node
 *
 * Router is essential part that connects several MAVLink devices together.
 * In general there are three device classes that router uses:
 * - a FCU endpoint - should be faced to autopilot firmware(s),
 * - a GCS endpoint - that ep connects control software
 * - a UAS endpoint - special type of endpoint that is used to connect MAVROS UAS node(s) to FCU(s)
 *
 * Some traffic rules:
 * 1. FCU broadcast -> GCS, UAS, but not to any other FCU
 * 2. FCU targeted system/component -> GCS/UAS endpoint that have matching address
 * 3. FCU targeted system -> same as for p.2
 * 4. GCS broadcast -> FCU, UAS
 * 5. GCS targeted -> FCU/UAS matching addr
 * 6. UAS broadcast -> FCU, GCS
 * 7. UAS targeted -> FCU/GCS
 */
/**
 * Where a message goes: an endpoint, and one of its peers or all of them (0).
 */
struct RouteTarget
{
  RouteTarget() = default;

  template<typename T>
  RouteTarget(const std::shared_ptr<T> & ep_, peer_t peer_ = 0)  // NOLINT(runtime/explicit)
  : ep(ep_), peer(peer_)
  {}

  Endpoint::SharedPtr ep;
  peer_t peer {0};
  std::shared_ptr<void> tx;   //!< ep->tx_handle() at the time the index was built
};

class Router : public rclcpp::Node
{
public:
  RCLCPP_SMART_PTR_DEFINITIONS(Router)

  using StrV = std::vector<std::string>;

  explicit Router(const std::string & node_name = "mavros_router")
  : Router(rclcpp::NodeOptions(), node_name) {}

  explicit Router(
    const rclcpp::NodeOptions & options,
    const std::string & node_name = "mavros_router")
  : rclcpp::Node(node_name,
      options /* rclcpp::NodeOptions(options).use_intra_process_comms(true) */),
    router_io_runner(),
    endpoints{}, stat_msg_routed(0), stat_msg_sent(0), stat_msg_dropped(0),
    diagnostic_updater(this, 5.0)
  {
    RCLCPP_DEBUG(this->get_logger(), "Start mavros::router::Router initialization...");

    this->declare_parameter<StrV>("fcu_urls", StrV());
    this->declare_parameter<StrV>("gcs_urls", StrV());
    this->declare_parameter<StrV>("uas_urls", StrV());

    rcl_interfaces::msg::ParameterDescriptor signing_key_desc;
    signing_key_desc.description =
      "Path to a file with a MAVLink v2 signing key (32 bytes as 64 hex characters) "
      "used for links that do not set signing_key in their URL";
    this->declare_parameter<std::string>("signing_key", "", signing_key_desc);
    rcl_interfaces::msg::ParameterDescriptor signing_link_id_desc;
    signing_link_id_desc.description =
      "MAVLink v2 signing link id (0..255) for links that do not set signing_link_id in their URL";
    this->declare_parameter<int64_t>("signing_link_id", 0, signing_link_id_desc);
    rcl_interfaces::msg::ParameterDescriptor accept_unsigned_desc;
    accept_unsigned_desc.description =
      "Accept unsigned frames on signing links that do not set accept_unsigned in their URL";
    this->declare_parameter<bool>("accept_unsigned", false, accept_unsigned_desc);
    load_signing_params();

    // Read-only: the io thread starts below, so later changes would not apply.
    rcl_interfaces::msg::ParameterDescriptor rt_desc;
    rt_desc.description = "SCHED_FIFO priority for the router io thread, 0 disables";
    rt_desc.read_only = true;
    const int rt_prio = this->declare_parameter<int>("rt_sched_fifo_priority", 0, rt_desc);

    add_service = this->create_service<mavros_msgs::srv::EndpointAdd>(
      "~/add_endpoint",
      [this](
        const mavros_msgs::srv::EndpointAdd::Request::SharedPtr request,
        mavros_msgs::srv::EndpointAdd::Response::SharedPtr response)
      {
        this->add_endpoint(request, response);
      });
    del_service = this->create_service<mavros_msgs::srv::EndpointDel>(
      "~/del_endpoint",
      [this](
        const mavros_msgs::srv::EndpointDel::Request::SharedPtr request,
        mavros_msgs::srv::EndpointDel::Response::SharedPtr response)
      {
        this->del_endpoint(request, response);
      });

    // try to reconnect endpoint each 30 seconds
    reconnect_timer =
      this->create_wall_timer(30s, [this]() {this->periodic_reconnect_endpoints();});

    // Collect garbage addrs each minute by default. A remote that stays
    // silent for one to two periods is forgotten.
    rcl_interfaces::msg::ParameterDescriptor stale_desc;
    stale_desc.description =
      "Period of the stale remote address sweep, seconds. A remote silent for "
      "one to two periods is forgotten, a learned UDP peer with no remotes "
      "left is dropped at the sweep after that";
    stale_desc.read_only = true;
    const double stale_period = std::max(
      1.0, this->declare_parameter<double>("stale_remote_period", 60.0, stale_desc));
    stale_addrs_timer = this->create_wall_timer(
      std::chrono::duration<double>(stale_period),
      [this]() {this->periodic_clear_stale_remote_addrs();});

    // A peer tells us which systems and components are behind it, and may
    // tell anything. That bounds what one of them can make the router keep.
    rcl_interfaces::msg::ParameterDescriptor remotes_desc;
    remotes_desc.description =
      "Limit of remote addresses (systems and their components) learned from "
      "one peer of an endpoint. Further ones are routed, but not learned";
    remotes_desc.read_only = true;
    max_remotes_per_peer = static_cast<size_t>(std::max<int64_t>(
        2, this->declare_parameter<int64_t>("max_remotes_per_peer", 1024, remotes_desc)));

    diagnostic_updater.setHardwareID("none");  // NOTE: router connects several hardwares
    diagnostic_updater.add("MAVROS Router", this, &Router::diag_run);

    std::stringstream ss;
    for (auto & s : mavconn::MAVConnInterface::get_known_dialects()) {
      ss << " " << s;
    }

    RCLCPP_INFO(get_logger(), "Built-in SIMD instructions: %s", Eigen::SimdInstructionSetsInUse());
    RCLCPP_INFO(get_logger(), "Built-in MAVLink package version: %s", mavlink::version);
    RCLCPP_INFO(get_logger(), "Known MAVLink dialects:%s", ss.str().c_str());
    RCLCPP_INFO(get_logger(), "MAVROS Router started");

    router_io_runner.start(
      [this, rt_prio]() {
        mavconn::utils::set_this_thread_name("router-io");
        if (rt_prio > 0) {
          int ret = mavconn::utils::set_this_thread_sched_fifo(rt_prio);
          if (ret != 0) {
            RCLCPP_WARN(
              this->get_logger(), "router-io: SCHED_FIFO priority %d failed: %s",
              rt_prio, std::strerror(ret));
          }
        }
        this->router_io_runner.io().run();
      });

    // Delay parameter callback initialization so that endpoints are not
    // created before we leave the constructor.
    startup_delay_timer = this->create_wall_timer(
      10ms, [this]() {
        this->startup_delay_timer->cancel();
        this->param_init_once();
      });
  }

  ~Router() override
  {
    startup_delay_timer->cancel();
    reconnect_timer->cancel();
    stale_addrs_timer->cancel();
    router_io_runner.shutdown_owned();

    // The io thread is joined, so no link callback can run any more. Detach
    // the endpoints: an endpoint that is still held elsewhere must not keep a
    // pointer to this Router.
    for (auto & kv : endpoints) {
      kv.second->close();
      kv.second->parent = nullptr;
    }
    endpoints.clear();
    reset_index();
  }

  void route_message(Endpoint::SharedPtr src, const mavlink_message_t * msg, const Framing framing);

  [[nodiscard]] asio::io_context * get_shared_io()
  {
    return &router_io_runner.io();
  }

  [[nodiscard]] mavconn::SigningOptions get_signing_defaults() const
  {
    mavconn::SigningOptions options;
    if (!signing_key.empty()) {
      options.key_file = signing_key;
    }
    options.link_id = signing_link_id;
    options.accept_unsigned = accept_unsigned;
    return options;
  }

private:
  friend class Endpoint;
  friend class TestRouter;
  friend class E2ERouter;
  friend class BenchmarkRouter;
  friend class RouterSelectBenchmark;

  static std::atomic<id_t> id_counter;
  mavconn::IoContextRunner router_io_runner;

  std::shared_mutex mu;

  // map stores all routing endpoints
  std::unordered_map<id_t, Endpoint::SharedPtr> endpoints;

  // Reverse reachability index: remote address -> endpoints (and their peers)
  // that can receive on it.
  //
  // It is immutable once built. A change (endpoint added or removed, remote
  // learned or forgotten) only raises remote_index_dirty; the next routed
  // message builds a new index and publishes it under a new version.
  // A routing thread keeps its own reference to the index it last used and
  // compares versions, so routing a message takes no shared lock and writes
  // no shared memory besides the counters. When an index is replaced, the
  // references of all threads to the old one are dropped.
  using RouteIndex = std::unordered_map<addr_t, std::vector<RouteTarget>>;
  std::mutex index_mutex;                           // guards remote_index
  std::shared_ptr<const RouteIndex> remote_index;   // the published index
  std::atomic<uint64_t> remote_index_version{0};    // unique over all routers
  std::atomic<bool> remote_index_dirty{true};

  size_t max_remotes_per_peer {1024};
  std::string signing_key;
  uint8_t signing_link_id {0};
  bool accept_unsigned {false};

  // Written for every message, by every routing thread: kept off the cache
  // line of the index version and flag above, which the same threads only read.
  alignas(64) std::atomic<size_t> stat_msg_routed;  //!< amount of messages came to route_messages()
  std::atomic<size_t> stat_msg_sent;        //!< amount of messages sent
  std::atomic<size_t> stat_msg_dropped;     //!< amount of messages dropped

  rclcpp::Service<mavros_msgs::srv::EndpointAdd>::SharedPtr add_service;
  rclcpp::Service<mavros_msgs::srv::EndpointDel>::SharedPtr del_service;
  rclcpp::TimerBase::SharedPtr reconnect_timer;
  rclcpp::TimerBase::SharedPtr stale_addrs_timer;
  rclcpp::Node::OnSetParametersCallbackHandle::SharedPtr set_parameters_handle_ptr;
  rclcpp::TimerBase::SharedPtr startup_delay_timer;
  diagnostic_updater::Updater diagnostic_updater;

  void add_endpoint(
    const mavros_msgs::srv::EndpointAdd::Request::SharedPtr request,
    mavros_msgs::srv::EndpointAdd::Response::SharedPtr response);
  void del_endpoint(
    const mavros_msgs::srv::EndpointDel::Request::SharedPtr request,
    mavros_msgs::srv::EndpointDel::Response::SharedPtr response);

  void periodic_reconnect_endpoints();
  void periodic_clear_stale_remote_addrs();

  // Build remote_index from the current endpoints and publish it.
  // Caller must hold index_mutex.
  void rebuild_remote_index();
  // Publish an empty index; the next routed message builds a real one.
  void reset_index();
  // The index to route with and its version, from the thread's cache when
  // it is current. release_index() gives both back to the cache.
  std::shared_ptr<const RouteIndex> acquire_index(uint64_t & version);
  void release_index(std::shared_ptr<const RouteIndex> && index, uint64_t version);

  std::once_flag param_init_flag;
  void load_signing_params()
  {
    signing_key = this->get_parameter("signing_key").as_string();
    const auto link_id = this->get_parameter("signing_link_id").as_int();
    if (link_id < 0 || link_id > 255) {
      RCLCPP_ERROR(
        this->get_logger(), "signing_link_id=%s is outside 0..255, using 0",
        std::to_string(link_id).c_str());
      signing_link_id = 0;
    } else {
      signing_link_id = static_cast<uint8_t>(link_id);
    }
    accept_unsigned = this->get_parameter("accept_unsigned").as_bool();
  }

  void param_init()
  {
    load_signing_params();
    set_parameters_handle_ptr =
      this->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & parameters) {
        return this->on_set_parameters_cb(parameters);
      });

    auto params = get_parameters({"fcu_urls", "gcs_urls", "uas_urls"});
    on_set_parameters_cb(params);
  }

  void param_init_once()
  {
    std::call_once(param_init_flag, &Router::param_init, this);
  }

  rcl_interfaces::msg::SetParametersResult on_set_parameters_cb(
    const std::vector<rclcpp::Parameter> & parameters);

  void diag_run(diagnostic_updater::DiagnosticStatusWrapper & stat);
};

/**
 * MAVConnEndpoint implements Endpoint for FCU or GCS connection
 * via good old libmavconn url's
 *
 * Clients of a TCP / WebSocket server and remotes of a UDP socket are peers
 * of the endpoint: a targeted message goes only to the peer the target was
 * heard from.
 *
 * NOTE(vooon): do we still need PX4 USB quirk?
 */
class MAVConnEndpoint : public Endpoint
{
public:
  MAVConnEndpoint()
  : Endpoint(),
    stat_last_drop_count(0)
  {}

  ~MAVConnEndpoint()
  {
    close();
  }

  mavconn::MAVConnInterface::Ptr link;       // connection, guarded by tx_mutex
  size_t stat_last_drop_count;
  std::set<peer_t> idle_peers;               // peers without remotes at the last sweep

  void drop_idle_peers() override;

  mavconn::MAVConnInterface::Ptr get_link()
  {
    std::lock_guard<std::mutex> lock(tx_mutex);
    return link;
  }

  std::shared_ptr<void> tx_handle() override
  {
    return get_link();
  }

  void send_message_via(
    const std::shared_ptr<void> & handle,
    const mavlink_message_t * msg, const Framing framing,
    const std::string & from_frame_id, peer_t peer) override;

  bool is_open() override;
  std::pair<bool, std::string> open() override;
  void close() override;
  bool has_signing_enabled() override;

  void send_message(
    const mavlink_message_t * msg, const Framing framing = Framing::ok,
    const std::string & from_frame_id = "", peer_t peer = 0) override;

  void diag_run(diagnostic_updater::DiagnosticStatusWrapper & stat) override;
};

/**
 * ROSEndpoint implements Endpoint for UAS node
 *
 * That endpoint converts mavlink messages to ROS2 IDL
 * and passes them through DDL messaging or intra-process comms.
 *
 * Each drone would have separate UAS node
 */
class ROSEndpoint : public Endpoint
{
public:
  ROSEndpoint()
  : Endpoint()
  {}

  ~ROSEndpoint()
  {
    close();
  }

  rclcpp::Subscription<mavros_msgs::msg::Mavlink>::SharedPtr sink;       // UAS -> FCU
  rclcpp::Publisher<mavros_msgs::msg::Mavlink>::SharedPtr source;        // FCU -> UAS

  std::shared_ptr<void> tx_handle() override
  {
    std::lock_guard<std::mutex> lock(tx_mutex);
    return source;
  }

  void send_message_via(
    const std::shared_ptr<void> & handle,
    const mavlink_message_t * msg, const Framing framing,
    const std::string & from_frame_id, peer_t peer) override;

  bool is_open() override;
  std::pair<bool, std::string> open() override;
  void close() override;

  void send_message(
    const mavlink_message_t * msg, const Framing framing = Framing::ok,
    const std::string & from_frame_id = "", peer_t peer = 0) override;

  void diag_run(diagnostic_updater::DiagnosticStatusWrapper & stat) override;

private:
  void ros_recv_message(mavros_msgs::msg::Mavlink::UniquePtr rmsg);
  void publish(
    rclcpp::Publisher<mavros_msgs::msg::Mavlink> * pub,
    const mavlink_message_t * msg, const Framing framing, const std::string & from_frame_id);
};

}   // namespace router
}   // namespace mavros

#endif  // MAVROS__MAVROS_ROUTER_HPP_
