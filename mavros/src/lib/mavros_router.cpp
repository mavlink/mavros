/*
 * Copyright 2021 Vladimir Ermakov.
 *
 * This file is part of the mavros package and subject to the license terms
 * in the top-level LICENSE file of the mavros repository.
 * https://github.com/mavlink/mavros/tree/master/LICENSE.md
 */
/**
 * @brief Mavros Router class
 * @file mavros_router.cpp
 * @author Vladimir Ermakov <vooon341@gmail.com>
 */

#include <algorithm>
#include <memory>
#include <vector>
#include <string>
#include <set>
#include <utility>

#include "mavconn/inline_vector.hpp"
#include "mavros/mavros_router.hpp"
#include "rcpputils/asserts.hpp"

using namespace mavros::router;  // NOLINT
using rclcpp::QoS;

using unique_lock = std::unique_lock<std::shared_mutex>;
using shared_lock = std::shared_lock<std::shared_mutex>;

namespace
{
// Routing targets are bounded by the endpoint count (>> the MAVLink 255-system
// limit), and typically there are only a few, so an inline buffer avoids a heap
// allocation per routed message.
constexpr size_t kMaxRoutingTargets = 32;
using TargetList = mavconn::utils::InlineVector<
  mavros::router::RouteTarget, kMaxRoutingTargets>;
}   // namespace

std::atomic<id_t> Router::id_counter {1000};

static inline uint8_t get_msg_byte(const mavlink_message_t * msg, uint8_t offset)
{
  return (offset < msg->len) ? _MAV_PAYLOAD(msg)[offset] : 0;
}

void Router::route_message(
  Endpoint::SharedPtr src, const mavlink_message_t * msg,
  const Framing framing)
{
  this->stat_msg_routed.fetch_add(1, std::memory_order_relaxed);

  // find message destination target
  addr_t target_addr = 0x0000;
  auto msg_entry = ::mavlink::mavlink_get_msg_entry(msg->msgid);
  if (msg_entry) {
    if (msg_entry->flags & MAV_MSG_ENTRY_FLAG_HAVE_TARGET_SYSTEM) {
      target_addr |= get_msg_byte(msg, msg_entry->target_system_ofs) << 8;
    }
    if (msg_entry->flags & MAV_MSG_ENTRY_FLAG_HAVE_TARGET_COMPONENT) {
      target_addr |= get_msg_byte(msg, msg_entry->target_component_ofs);
    }
  }

  // Targeted matches win over broadcast; if an addressed message matched
  // nothing, fall back to the broadcast set.
  // The index is immutable and stays borrowed for the duration of the call,
  // which also keeps the endpoints in it alive.
  auto index = acquire_index();

  auto send_to = [&](addr_t addr) -> size_t {
      auto it = index->find(addr);
      if (it == index->end()) {
        return 0;
      }

      size_t cnt = 0;
      for (const auto & dest : it->second) {
        if (src->id == dest.ep->id) {
          continue;     // do not echo message, not even to other peers of the endpoint
        }
        if (src->link_type == dest.ep->link_type) {
          continue;     // drop messages between same type FCU/GCS/UAS
        }
        dest.ep->send_message(msg, framing, src->frame_id(), dest.peer);
        cnt++;
      }
      return cnt;
    };

  bool targeted_hit = false;
  size_t sent_cnt = 0;
  if (target_addr != 0x0000) {
    sent_cnt = send_to(target_addr);
    targeted_hit = sent_cnt > 0;
  }
  if (sent_cnt == 0) {
    // broadcast, or a targeted message that matched nothing
    sent_cnt = send_to(0x0000);
  }

  release_index(std::move(index));

  // update stats
  if (sent_cnt != 0) {
    this->stat_msg_sent.fetch_add(sent_cnt, std::memory_order_relaxed);
  } else {
    this->stat_msg_dropped.fetch_add(1, std::memory_order_relaxed);

    auto lg = get_logger();
    auto clock = get_clock();

    // The effective routing target: targeted on hit, broadcast on fallback.
    const addr_t log_addr = targeted_hit ? target_addr : 0x0000;

    RCLCPP_WARN_THROTTLE(
      lg,
      *clock, 10000, "Message dropped: msgid: %d, source: %d.%d, target: %d.%d", msg->msgid,
      msg->sysid, msg->compid, log_addr >> 8,
      log_addr & 0xff);
  }
}

namespace
{
// Versions are unique in the process, so that an index cached by a thread
// is never taken for the one of another Router.
std::atomic<uint64_t> index_version_counter {0};

struct IndexCache
{
  uint64_t version {0};
  std::shared_ptr<const void> index;
};

thread_local IndexCache index_cache;
}  // namespace

void Router::rebuild_remote_index()
{
  // Caller must hold index_mutex.
  // Lock order: index_mutex -> mu -> remote_addrs_mutex.
  auto index = std::make_shared<RouteIndex>();

  {
    std::shared_lock lock(mu);
    for (const auto & kv : endpoints) {
      const auto & ep = kv.second;
      std::shared_lock ep_lock(ep->remote_addrs_mutex);
      for (addr_t key : ep->remote_addrs) {
        (*index)[remote_addr(key)].push_back(RouteTarget(ep, remote_peer(key)));
      }
    }
  }

  remote_index = std::move(index);
  remote_index_version.store(++index_version_counter, std::memory_order_release);
}

void Router::reset_index()
{
  std::lock_guard<std::mutex> lock(index_mutex);

  remote_index = std::make_shared<RouteIndex>();
  remote_index_version.store(++index_version_counter, std::memory_order_release);
  remote_index_dirty.store(true, std::memory_order_release);
}

std::shared_ptr<const Router::RouteIndex> Router::acquire_index()
{
  // A change was flagged: build a new index. The flag is cleared under the
  // mutex, so whoever saw it raised waits here for the new index.
  if (remote_index_dirty.load(std::memory_order_acquire)) {
    std::lock_guard<std::mutex> lock(index_mutex);
    if (remote_index_dirty.exchange(false)) {
      rebuild_remote_index();
    }
  }

  // Hot path: the thread already holds the current index. Two loads of
  // read-mostly atomics and a move of a thread-local pointer.
  auto & cache = index_cache;
  if (cache.index && cache.version == remote_index_version.load(std::memory_order_acquire)) {
    // Taken out of the cache while in use: a nested route_message() on this
    // thread then fetches its own reference instead of sharing this one.
    return std::static_pointer_cast<const RouteIndex>(std::move(cache.index));
  }

  std::lock_guard<std::mutex> lock(index_mutex);
  if (!remote_index) {
    remote_index = std::make_shared<RouteIndex>();
  }
  cache.version = remote_index_version.load(std::memory_order_relaxed);
  return remote_index;
}

void Router::release_index(std::shared_ptr<const RouteIndex> && index)
{
  index_cache.index = std::move(index);
}

void Router::add_endpoint(
  const mavros_msgs::srv::EndpointAdd::Request::SharedPtr request,
  mavros_msgs::srv::EndpointAdd::Response::SharedPtr response)
{
  auto lg = get_logger();

  RCLCPP_INFO(
    lg, "Requested to add endpoint: type: %d, url: %s", request->type,
    request->url.c_str());

  if (request->type > mavros_msgs::srv::EndpointAdd::Request::TYPE_UAS) {
    RCLCPP_ERROR(lg, "Unknown endpoint type");
    response->successful = false;
    response->reason = "unknown link type";
    return;
  }

  id_t id = id_counter.fetch_add(1);

  Endpoint::SharedPtr ep;
  if (request->type == mavros_msgs::srv::EndpointAdd::Request::TYPE_UAS) {
    ep = std::make_shared<ROSEndpoint>();
  } else {
    ep = std::make_shared<MAVConnEndpoint>();
  }

  ep->parent = this;
  ep->set_id(id);
  ep->link_type = static_cast<Endpoint::Type>(request->type);
  ep->url = request->url;

  {
    unique_lock lock(mu);
    this->endpoints[id] = ep;
  }
  // New endpoint accepts broadcasts by default (Endpoint ctor seeded {0}).
  remote_index_dirty.store(true, std::memory_order_release);
  this->diagnostic_updater.add(
    ep->diag_name(),
    [ep](diagnostic_updater::DiagnosticStatusWrapper & stat) {
      ep->diag_run(stat);
    });
  RCLCPP_INFO(lg, "Endpoint link[%d] created", id);

  auto result = ep->open();
  if (result.first) {
    RCLCPP_INFO(lg, "link[%d] opened successfully", id);
  } else {
    RCLCPP_ERROR(lg, "link[%d] open failed: %s", id, result.second.c_str());
  }

  response->successful = result.first;
  response->reason = result.second;
  response->id = id;
}

void Router::del_endpoint(
  const mavros_msgs::srv::EndpointDel::Request::SharedPtr request,
  mavros_msgs::srv::EndpointDel::Response::SharedPtr response)
{
  auto lg = get_logger();
  Endpoint::SharedPtr endpoint_to_remove;
  std::string endpoint_diag_name;

  if (request->id != 0) {
    RCLCPP_INFO(lg, "Requested to del endpoint id: %d", request->id);
    {
      // The index holds its endpoints by SharedPtr, so a route in progress
      // on another thread stays valid; it may still deliver to the endpoint,
      // which is closed below and drops the message.
      unique_lock lock(mu);
      auto it = this->endpoints.find(request->id);
      if (it != this->endpoints.end() ) {
        endpoint_to_remove = it->second;
        endpoint_diag_name = it->second->diag_name();
        this->endpoints.erase(it);
        remote_index_dirty.store(true, std::memory_order_release);
        response->successful = true;
      }
    }
    if (endpoint_to_remove) {
      endpoint_to_remove->close();
      this->diagnostic_updater.removeByName(endpoint_diag_name);
    }
    return;
  }

  RCLCPP_INFO(
    lg, "Requested to del endpoint type: %d url: %s", request->type,
    request->url.c_str());
  {
    unique_lock lock(mu);
    for (auto it = this->endpoints.cbegin(); it != this->endpoints.cend(); it++) {
      if (it->second->url == request->url &&
        it->second->link_type == static_cast<Endpoint::Type>(request->type))
      {
        endpoint_to_remove = it->second;
        endpoint_diag_name = it->second->diag_name();
        this->endpoints.erase(it);
        remote_index_dirty.store(true, std::memory_order_release);
        response->successful = true;
        break;
      }
    }
  }
  if (endpoint_to_remove) {
    endpoint_to_remove->close();
    this->diagnostic_updater.removeByName(endpoint_diag_name);
  }
}

rcl_interfaces::msg::SetParametersResult Router::on_set_parameters_cb(
  const std::vector<rclcpp::Parameter> & parameters)
{
  auto lg = get_logger();
  rcl_interfaces::msg::SetParametersResult result{};

  RCLCPP_DEBUG(lg, "params callback");

  using Type = Endpoint::Type;

  auto get_existing_set = [this](Type type) -> std::set<std::string> {
      shared_lock lock(this->mu);

      std::set<std::string> ret;

      for (const auto & kv : this->endpoints) {
        if (kv.second->link_type != type) {
          continue;
        }

        ret.emplace(kv.second->url);
      }

      return ret;
    };

  auto update_endpoints = [&, this](const rclcpp::Parameter & parameter, Type type) {
      RCLCPP_DEBUG(lg, "Processing urls parameter: %s", parameter.get_name().c_str());

      auto urls = parameter.as_string_array();
      std::set<std::string> urls_set(urls.begin(), urls.end());
      auto existing_set = get_existing_set(type);

      std::set<std::string> to_add{}, to_del{};
      std::set_difference(
        urls_set.begin(), urls_set.end(), existing_set.begin(),
        existing_set.end(), std::inserter(to_add, to_add.begin()));
      std::set_difference(
        existing_set.begin(), existing_set.end(), urls_set.begin(),
        urls_set.end(), std::inserter(to_del, to_del.begin()));

      for (auto url : to_add) {
        auto req = std::make_shared<mavros_msgs::srv::EndpointAdd::Request>();
        auto resp = std::make_shared<mavros_msgs::srv::EndpointAdd::Response>();

        req->type = utils::enum_value(type);
        req->url = url;

        this->add_endpoint(req, resp);
      }

      for (auto url : to_del) {
        auto req = std::make_shared<mavros_msgs::srv::EndpointDel::Request>();
        auto resp = std::make_shared<mavros_msgs::srv::EndpointDel::Response>();

        req->type = utils::enum_value(type);
        req->url = url;

        this->del_endpoint(req, resp);
      }
    };

  result.successful = true;
  for (const auto & parameter : parameters) {
    const auto name = parameter.get_name();
    if (name == "fcu_urls") {
      update_endpoints(parameter, Type::fcu);
    } else if (name == "gcs_urls") {
      update_endpoints(parameter, Type::gcs);
    } else if (name == "uas_urls") {
      update_endpoints(parameter, Type::uas);
    } else {
      result.successful = false;
      result.reason = "unknown parameter";
    }
  }

  return result;
}

void Router::periodic_reconnect_endpoints()
{
  shared_lock lock(mu);
  auto lg = get_logger();

  RCLCPP_DEBUG(lg, "start reconnecting...");

  for (auto & kv : this->endpoints) {
    auto & p = kv.second;

    if (p->is_open()) {
      continue;
    }

    RCLCPP_INFO(lg, "link[%d] trying to reconnect...", p->id);
    auto result = p->open();

    if (result.first) {
      RCLCPP_INFO(lg, "link[%d] reconnected", p->id);
    } else {
      RCLCPP_ERROR(lg, "link[%d] reconnect failed: %s", p->id, result.second.c_str());
    }
  }
}

void Router::periodic_clear_stale_remote_addrs()
{
  unique_lock lock(mu);
  auto lg = get_logger();

  RCLCPP_DEBUG(lg, "clear stale remotes");
  for (auto & kv : this->endpoints) {
    auto & p = kv.second;
    bool changed = false;
    {
      std::unique_lock<std::shared_mutex> endpoint_lock(p->remote_addrs_mutex);

      // Step 1: remove any stale addrs that still there
      //         (hadn't been removed by Endpoint::recv_message())
      for (auto addr : p->stale_addrs) {
        if (addr != 0x0000 && p->remote_addrs.erase(addr) != 0) {
          changed = true;
          RCLCPP_INFO(
            lg, "link[%d] removed stale remote address %d.%d", p->id,
            remote_addr(addr) >> 8, remote_addr(addr) & 0xff);
        }
      }

      // Step 2: re-initiate stale_addrs
      p->stale_addrs.clear();
      p->stale_addrs.insert(p->remote_addrs.begin(), p->remote_addrs.end());
      // every source has to pass the locked update once again to clear its mark
      p->invalidate_seen();
    }

    // Flag the reverse index for a rebuild only if the reachability set
    // actually changed. This timer also acts as a self-healing net for any
    // lost-update missed by the lazy route-side rebuild.
    if (changed) {
      remote_index_dirty.store(true, std::memory_order_relaxed);
    }

    // A peer that nobody talks through any more is let go.
    p->drop_idle_peers();
  }
}

void Router::diag_run(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  auto endpoints_len = [this]() -> auto {
      shared_lock lock(this->mu);
      return this->endpoints.size();
    } ();

  stat.addf("Endpoints", "%zu", endpoints_len);
  stat.addf("Messages routed", "%zu", stat_msg_routed.load());
  stat.addf("Messages sent", "%zu", stat_msg_sent.load());
  stat.addf("Messages dropped", "%zu", stat_msg_dropped.load());

  if (endpoints_len < 2) {
    stat.summary(2, "not enough endpoints");
  } else {
    stat.summary(0, "ok");
  }
}

void Endpoint::peer_closed(peer_t peer)
{
  if (peer == 0) {
    // The only peer of a single-peer link (a TCP client that lost its
    // connection): what was heard from it goes stale by itself.
    return;
  }

  bool changed = false;
  {
    std::unique_lock<std::shared_mutex> lock(this->remote_addrs_mutex);

    auto of_peer = [peer](addr_t key) {return remote_peer(key) == peer;};
    changed = std::erase_if(this->remote_addrs, of_peer) > 0;
    std::erase_if(this->stale_addrs, of_peer);
    this->invalidate_seen();
  }

  auto * nh = this->parent;
  if (!nh || !changed) {
    return;
  }

  nh->remote_index_dirty.store(true, std::memory_order_relaxed);
  RCLCPP_INFO(nh->get_logger(), "link[%d] peer %u is gone, its remotes removed", this->id, peer);
}

void Endpoint::recv_message(const mavlink_message_t * msg, const Framing framing, peer_t peer)
{
  rcpputils::assert_true(msg, "msg not nullptr");
  // rcpputils::assert_true(this->parent, "parent not nullptr");

  const addr_t sysid_addr = remote_key(peer, msg->sysid << 8);
  const addr_t sysid_compid_addr = remote_key(peer, (msg->sysid << 8) | msg->compid);

  bool new_sysid_addr = false;
  bool new_sysid_compid_addr = false;
  // Routes are not learned from a frame that failed the checksum or the
  // signature check: it says nothing reliable about its sender.
  // Address 0 is the broadcast, which every endpoint has as a whole already.
  const bool trusted = framing != Framing::bad_crc && framing != Framing::bad_signature;

  // Hot path: this source was already recorded since the last change of the
  // epoch, there is nothing to update. One slot per source, no lock.
  // The epoch is read before the update and stored with it: an invalidation
  // that runs in between makes the slot miss the next time.
  const uint32_t epoch = this->seen_epoch.load(std::memory_order_acquire);
  const uint64_t seen = (static_cast<uint64_t>(sysid_compid_addr) << 32) | epoch;
  auto & slot = this->seen_cache[
    (sysid_compid_addr ^ (sysid_compid_addr >> 8) ^ (sysid_compid_addr >> 16)) % SEEN_SLOTS];

  if (trusted && msg->sysid != 0 && slot.load(std::memory_order_relaxed) != seen) {
    std::unique_lock<std::shared_mutex> lock(this->remote_addrs_mutex);
    slot.store(seen, std::memory_order_relaxed);

    // save source addr to remote_addrs
    new_sysid_addr = this->remote_addrs.emplace(sysid_addr).second;
    new_sysid_compid_addr = this->remote_addrs.emplace(sysid_compid_addr).second;

    // and delete it from stale_addrs
    this->stale_addrs.erase(sysid_addr);
    this->stale_addrs.erase(sysid_compid_addr);
  }

  auto * nh = this->parent;
  if (!nh) {
    return;
  }
  if (new_sysid_addr || new_sysid_compid_addr) {
    // A new remote was learned: flag the router's reverse index so the next
    // routed message rebuilds. A relaxed store is enough -- the flag is just a
    // gate; index_mutex provides the real synchronization on rebuild.
    nh->remote_index_dirty.store(true, std::memory_order_relaxed);
    if (peer != 0) {
      RCLCPP_INFO(
        nh->get_logger(), "link[%d] detected remote address %d.%d at peer %u", this->id,
        msg->sysid, msg->compid, peer);
    } else {
      RCLCPP_INFO(
        nh->get_logger(), "link[%d] detected remote address %d.%d", this->id, msg->sysid,
        msg->compid);
    }
  }

  nh->route_message(shared_from_this(), msg, framing);
}

std::string Endpoint::diag_name()
{
  return utils::format("endpoint %d: %s", this->id, this->url.c_str());
}

bool MAVConnEndpoint::is_open()
{
  if (!this->link) {
    return false;
  }

  return this->link->is_open();
}

std::pair<bool, std::string> MAVConnEndpoint::open()
{
  auto * nh = this->parent;
  if (!nh) {
    return {false, "parent not set"};
  }

  try {
    auto weak_self = weak_from_this();
    auto new_link = mavconn::MAVConnInterface::open_url_no_connect(
      this->url, 1, mavconn::MAV_COMP_ID_UDP_BRIDGE, nh->get_shared_io());

    new_link->peer_message_received_cb =
      [weak_self](mavconn::PeerId peer, const mavlink_message_t * msg, const Framing framing) {
        if (auto self = weak_self.lock()) {
          self->recv_message(msg, framing, peer);
        }
      };
    new_link->peer_event_cb =
      [weak_self](mavconn::PeerId peer, mavconn::PeerEvent event) {
        if (event != mavconn::PeerEvent::closed) {
          return;
        }
        if (auto self = weak_self.lock()) {
          self->peer_closed(peer);
        }
      };

    // not necessary because router would not serialize mavlink::Message
    // but that is a good default
    new_link->set_protocol_version(mavconn::Protocol::V20);

    // TODO(vooon): message signing?

    this->idle_peers.clear();
    this->link = new_link;
    new_link->connect(mavconn::MAVConnInterface::ReceivedCb());
  } catch (mavconn::DeviceError & ex) {
    return {false, ex.what()};
  }

  return {true, ""};
}

void MAVConnEndpoint::close()
{
  if (!this->link) {
    return;
  }

  this->link->close();
  this->link.reset();
}

void MAVConnEndpoint::send_message(
  const mavlink_message_t * msg, const Framing framing,
  const std::string & from_frame_id [[maybe_unused]], peer_t peer)
{
  (void)framing;

  if (!this->link) {
    return;
  }

  this->link->send_message_to_ignore_drop(peer, msg);
}

void MAVConnEndpoint::drop_idle_peers()
{
  auto link_ = this->link;
  if (!link_) {
    return;
  }

  std::set<peer_t> active;
  {
    std::shared_lock<std::shared_mutex> lock(this->remote_addrs_mutex);
    for (auto key : this->remote_addrs) {
      active.insert(remote_peer(key));
    }
  }

  // Only peers the link learned from traffic (UDP senders) can be dropped.
  // One that had no remote at two sweeps in a row is gone; it becomes a peer
  // again with its next valid packet.
  std::set<peer_t> idle_now;
  for (const auto & peer : link_->get_peers()) {
    if (peer.fixed || peer.id == 0 || active.count(peer.id) != 0) {
      continue;
    }

    if (this->idle_peers.count(peer.id) != 0) {
      if (auto * nh = this->parent) {
        RCLCPP_INFO(
          nh->get_logger(), "link[%d] dropped idle peer %u (%s)", this->id, peer.id,
          peer.address.c_str());
      }
      link_->drop_peer(peer.id);
    } else {
      idle_now.insert(peer.id);
    }
  }
  this->idle_peers = std::move(idle_now);
}

void MAVConnEndpoint::diag_run(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  auto link_ = this->link;
  if (!link_) {
    stat.summary(2, "closed");
    return;
  }

  auto mav_status = link_->get_status();
  auto iostat = link_->get_iostat();
  const bool is_connected = link_->is_connected();
  const auto peers = link_->get_peers();

  stat.addf("Received packets", "%u", mav_status.packet_rx_success_count);
  stat.addf("Dropped packets", "%u", mav_status.packet_rx_drop_count);
  stat.addf("Buffer overruns", "%u", mav_status.buffer_overrun);
  stat.addf("Parse errors", "%u", mav_status.parse_error);
  stat.addf("Rx sequence number", "%u", mav_status.current_rx_seq);
  stat.addf("Tx sequence number", "%u", mav_status.current_tx_seq);

  stat.addf("Rx total bytes", "%u", iostat.rx_total_bytes);
  stat.addf("Tx total bytes", "%u", iostat.tx_total_bytes);
  stat.addf("Rx speed", "%f", iostat.rx_speed);
  stat.addf("Tx speed", "%f", iostat.tx_speed);

  std::set<addr_t> remote_addrs_copy;
  {
    std::shared_lock<std::shared_mutex> lock(this->remote_addrs_mutex);
    remote_addrs_copy = this->remote_addrs;
  }

  stat.addf("Remotes count", "%zu", remote_addrs_copy.size());

  size_t idx = 0;
  for (auto key : remote_addrs_copy) {
    const auto addr = remote_addr(key);
    const auto peer = remote_peer(key);
    if (peer != 0) {
      stat.addf(
        utils::format("Remote [%d]", idx++), "%d.%d at peer %u", addr >> 8, addr & 0xff, peer);
    } else {
      stat.addf(utils::format("Remote [%d]", idx++), "%d.%d", addr >> 8, addr & 0xff);
    }
  }

  stat.addf("Peers count", "%zu", peers.size());
  for (const auto & peer : peers) {
    stat.add(utils::format("Peer [%u]", peer.id), peer.address);
  }

  if (!is_connected) {
    // a client link that is (re)connecting
    stat.summary(1, "not connected");
  } else if (mav_status.packet_rx_drop_count > stat_last_drop_count) {
    stat.summaryf(
      1, "%d packages dropped since last report",
      mav_status.packet_rx_drop_count - stat_last_drop_count);
  } else {
    stat.summary(0, "ok");
  }

  stat_last_drop_count = mav_status.packet_rx_drop_count;
}

bool ROSEndpoint::is_open()
{
  return this->source && this->sink;
}

std::pair<bool, std::string> ROSEndpoint::open()
{
  auto * nh = this->parent;
  if (!nh) {
    return {false, "parent not set"};
  }

  try {
    auto qos = QoS(
      1000).best_effort().durability_volatile();
    this->source =
      nh->create_publisher<mavros_msgs::msg::Mavlink>(
      utils::format(
        "%s/%s", this->url.c_str(),
        "mavlink_source"), qos);
    this->sink = nh->create_subscription<mavros_msgs::msg::Mavlink>(
      utils::format("%s/%s", this->url.c_str(), "mavlink_sink"), qos,
      std::bind(&ROSEndpoint::ros_recv_message, this, std::placeholders::_1));
  } catch (rclcpp::exceptions::InvalidTopicNameError & ex) {
    return {false, ex.what()};
  }

  return {true, ""};
}

void ROSEndpoint::close()
{
  this->source.reset();
  this->sink.reset();
}

void ROSEndpoint::send_message(
  const mavlink_message_t * msg, const Framing framing,
  const std::string & from_frame_id, peer_t peer [[maybe_unused]])
{
  rcpputils::assert_true(msg, "msg not null");

  // NOTE(vooon): unique_ptr publish so intra-process subscribers (the UAS)
  // get the buffer without a copy.
  auto rmsg = std::make_unique<mavros_msgs::msg::Mavlink>();
  auto ok = mavros_msgs::mavlink::convert(*msg, *rmsg, utils::enum_value(framing));

  // don't fail if endpoint closed
  if (!this->source) {
    return;
  }

  auto * nh = this->parent;
  if (!nh) {
    return;
  }
  rmsg->header.stamp = nh->now();
  rmsg->header.frame_id = from_frame_id;

  if (ok) {
    this->source->publish(std::move(rmsg));
  } else {
    RCLCPP_ERROR(nh->get_logger(), "message conversion error");
  }
}

void ROSEndpoint::ros_recv_message(mavros_msgs::msg::Mavlink::UniquePtr rmsg)
{
  rcpputils::assert_true(!!rmsg, "rmsg not nullptr");

  mavlink::mavlink_message_t mmsg;

  auto ok = mavros_msgs::mavlink::convert(*rmsg, mmsg);
  auto framing = static_cast<Framing>(rmsg->framing_status);

  if (ok) {
    recv_message(&mmsg, framing);
  } else if (auto * nh = this->parent) {
    RCLCPP_ERROR(nh->get_logger(), "message conversion error");
  }
}

void ROSEndpoint::diag_run(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  // TODO(vooon): make some diagnostics

  std::set<addr_t> remote_addrs_copy;
  {
    std::shared_lock<std::shared_mutex> lock(this->remote_addrs_mutex);
    remote_addrs_copy = this->remote_addrs;
  }

  stat.addf("Remotes count", "%zu", remote_addrs_copy.size());

  size_t idx = 0;
  for (auto addr : remote_addrs_copy) {
    stat.addf(utils::format("Remote [%d]", idx++), "%d.%d", addr >> 8, addr & 0xff);
  }

  if (this->is_open()) {
    stat.summary(0, "ok");
  } else {
    stat.summary(2, "closed");
  }
}


#include <rclcpp_components/register_node_macro.hpp>  // NOLINT
RCLCPP_COMPONENTS_REGISTER_NODE(mavros::router::Router)
