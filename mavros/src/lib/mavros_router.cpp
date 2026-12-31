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
#include <thread>
#include <vector>
#include <string>
#include <set>
#include <utility>

#include "mavros/mavros_router.hpp"
#include "rcpputils/asserts.hpp"

using namespace mavros::router;  // NOLINT
using rclcpp::QoS;

using unique_lock = std::unique_lock<std::shared_mutex>;
using shared_lock = std::shared_lock<std::shared_mutex>;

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

  // The index is immutable and stays borrowed for the duration of the call,
  // which also keeps the endpoints in it, and what they send through, alive.
  uint64_t index_version = 0;
  auto index = acquire_index(index_version);

  // matched: the address is known somewhere, even if only on endpoints this
  // message must not go to (its source, or one of the same type).
  bool matched = false;
  auto send_to = [&](addr_t addr) -> size_t {
      auto it = index->find(addr);
      if (it == index->end() || it->second.empty()) {
        return 0;
      }

      matched = true;
      size_t cnt = 0;
      for (const auto & dest : it->second) {
        if (src->id == dest.ep->id) {
          continue;     // do not echo message, not even to other peers of the endpoint
        }
        if (src->link_type == dest.ep->link_type) {
          continue;     // drop messages between same type FCU/GCS/UAS
        }
        if (framing != Framing::ok && dest.ep->has_signing_enabled()) {
          continue;     // a signed link must never re-sign a bad frame
        }
        dest.ep->send_message_via(dest.tx, msg, framing, src->frame_id(), dest.peer);
        cnt++;
      }
      return cnt;
    };

  // As the MAVLink routing rules have it:
  // - no target system: broadcast, to everyone;
  // - target system and component: to where that component was heard, or,
  //   if it was heard nowhere, to where the system was;
  // - target system only: to where the system was heard;
  // - a system nobody heard of: nowhere. A targeted message is only sent to a
  //   known destination.
  size_t sent_cnt = 0;
  const addr_t target_system = target_addr & 0xff00;
  if (target_system == 0) {
    sent_cnt = send_to(0x0000);
  } else {
    if ((target_addr & 0x00ff) != 0) {
      sent_cnt = send_to(target_addr);
    }
    if (!matched) {
      sent_cnt = send_to(target_system);
    }
  }

  release_index(std::move(index), index_version);

  // update stats
  if (sent_cnt != 0) {
    this->stat_msg_sent.fetch_add(sent_cnt, std::memory_order_relaxed);
  } else {
    this->stat_msg_dropped.fetch_add(1, std::memory_order_relaxed);

    // Known, but only where this message does not go: nothing to report.
    if (!matched) {
      auto lg = get_logger();
      auto clock = get_clock();

      RCLCPP_WARN_THROTTLE(
        lg, *clock, 10000,
        "Message dropped, no route: msgid: %d, source: %d.%d, target: %d.%d", msg->msgid,
        msg->sysid, msg->compid, target_addr >> 8, target_addr & 0xff);
    }
  }
}

namespace
{
// Versions are unique in the process, so that an index cached by a thread
// is never taken for the one of another Router.
std::atomic<uint64_t> index_version_counter {0};

/**
 * The route index a thread used last.
 *
 * It belongs to its thread, with one exception: when an index is replaced,
 * the references to the old one are taken away from all threads, so that
 * what it holds (closed links, publishers of a destroyed node) does not
 * stay alive in a thread that routes nothing for a while. For that the
 * caches are registered, and each has a flag that is held for the few
 * instructions that touch it. The flag is on the thread's own cache line and
 * is never contended on the routing path.
 */
struct IndexCache
{
  std::atomic<bool> busy {false};
  uint64_t version {0};
  std::shared_ptr<const void> index;

  IndexCache();
  ~IndexCache();

  void lock()
  {
    while (busy.exchange(true, std::memory_order_acquire)) {
      std::this_thread::yield();
    }
  }

  void unlock()
  {
    busy.store(false, std::memory_order_release);
  }
};

struct CacheRegistry
{
  std::mutex mutex;
  std::vector<IndexCache *> caches;
};

CacheRegistry & cache_registry()
{
  // never destroyed: threads may end after the static destructors ran
  static auto * registry = new CacheRegistry();
  return *registry;
}

IndexCache::IndexCache()
{
  auto & registry = cache_registry();
  std::lock_guard<std::mutex> lock(registry.mutex);
  registry.caches.push_back(this);
}

IndexCache::~IndexCache()
{
  auto & registry = cache_registry();
  std::lock_guard<std::mutex> lock(registry.mutex);
  std::erase(registry.caches, this);
}

//! Take the references to that version of an index away from all threads.
void purge_cached_index(uint64_t version)
{
  if (version == 0) {
    return;
  }

  std::vector<std::shared_ptr<const void>> released;
  {
    auto & registry = cache_registry();
    std::lock_guard<std::mutex> lock(registry.mutex);
    for (auto * cache : registry.caches) {
      std::lock_guard<IndexCache> cache_lock(*cache);
      if (cache->version == version && cache->index) {
        released.push_back(std::move(cache->index));
        cache->version = 0;
      }
    }
  }
  // what the index held is destroyed here, outside of the locks
}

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
      const auto tx = ep->tx_handle();
      std::shared_lock ep_lock(ep->remote_addrs_mutex);
      for (addr_t key : ep->remote_addrs) {
        RouteTarget target(ep, remote_peer(key));
        target.tx = tx;
        (*index)[remote_addr(key)].push_back(std::move(target));
      }
    }
  }

  const uint64_t old_version = remote_index_version.load(std::memory_order_relaxed);
  remote_index = std::move(index);
  remote_index_version.store(++index_version_counter, std::memory_order_release);
  purge_cached_index(old_version);
}

void Router::reset_index()
{
  std::lock_guard<std::mutex> lock(index_mutex);

  const uint64_t old_version = remote_index_version.load(std::memory_order_relaxed);
  remote_index = std::make_shared<RouteIndex>();
  remote_index_version.store(++index_version_counter, std::memory_order_release);
  remote_index_dirty.store(true, std::memory_order_release);
  purge_cached_index(old_version);
}

std::shared_ptr<const Router::RouteIndex> Router::acquire_index(uint64_t & version)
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
  // read-mostly atomics, the thread's own flag, and a move of a pointer.
  {
    auto & cache = index_cache;
    std::lock_guard<IndexCache> cache_lock(cache);
    if (cache.index && cache.version == remote_index_version.load(std::memory_order_acquire)) {
      // Taken out of the cache while in use: a nested route_message() on this
      // thread then fetches its own reference instead of sharing this one.
      version = cache.version;
      return std::static_pointer_cast<const RouteIndex>(std::move(cache.index));
    }
  }

  // not under the cache flag: purge_cached_index() takes them the other way round
  std::lock_guard<std::mutex> lock(index_mutex);
  if (!remote_index) {
    remote_index = std::make_shared<RouteIndex>();
  }
  version = remote_index_version.load(std::memory_order_relaxed);
  return remote_index;
}

void Router::release_index(std::shared_ptr<const RouteIndex> && index, uint64_t version)
{
  // Replaced meanwhile: not worth keeping, and must not outlive its purge.
  if (version != remote_index_version.load(std::memory_order_acquire)) {
    return;
  }

  // Index and version go back together.
  auto & cache = index_cache;
  std::lock_guard<IndexCache> cache_lock(cache);
  cache.version = version;
  cache.index = std::move(index);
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

  // Signing defaults apply to links opened by this call, in any parameter order.
  for (const auto & parameter : parameters) {
    if (parameter.get_name() != "signing_link_id") {
      continue;
    }
    const auto link_id = parameter.as_int();
    if (link_id < 0 || link_id > 255) {
      result.successful = false;
      result.reason = "signing_link_id must be in range 0..255";
      return result;
    }
  }
  for (const auto & parameter : parameters) {
    const auto name = parameter.get_name();
    if (name == "signing_key") {
      signing_key = parameter.as_string();
    } else if (name == "signing_link_id") {
      signing_link_id = static_cast<uint8_t>(parameter.as_int());
    } else if (name == "accept_unsigned") {
      accept_unsigned = parameter.as_bool();
    }
  }

  result.successful = true;
  for (const auto & parameter : parameters) {
    const auto name = parameter.get_name();
    if (name == "signing_key" || name == "signing_link_id" || name == "accept_unsigned") {
      continue;
    }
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

void Endpoint::routes_changed()
{
  if (auto * nh = this->parent) {
    nh->remote_index_dirty.store(true, std::memory_order_release);
  }
}

void Endpoint::forget_peers()
{
  {
    std::unique_lock<std::shared_mutex> lock(this->remote_addrs_mutex);

    auto of_a_peer = [](addr_t key) {return remote_peer(key) != 0;};
    std::erase_if(this->remote_addrs, of_a_peer);
    std::erase_if(this->stale_addrs, of_a_peer);
    this->invalidate_seen();
  }

  routes_changed();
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

  // Rejected frames are not routed: bad signatures never pass, and a bad CRC
  // on a signing link may hide an unknown id or bad signature.
  if (framing == Framing::bad_signature ||
    (framing == Framing::bad_crc && this->has_signing_enabled()))
  {
    if (auto * nh = this->parent) {
      nh->stat_msg_dropped.fetch_add(1, std::memory_order_relaxed);
    }
    return;
  }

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

  auto * nh = this->parent;
  bool over_limit = false;

  if (trusted && msg->sysid != 0 && slot.load(std::memory_order_relaxed) != seen) {
    std::unique_lock<std::shared_mutex> lock(this->remote_addrs_mutex);

    // A source not known yet: the peer may have as many as the limit allows.
    // The keys of one peer are next to each other in the set.
    if (nh && this->remote_addrs.count(sysid_compid_addr) == 0) {
      const auto first = this->remote_addrs.lower_bound(remote_key(peer, 0x0000));
      const auto last = this->remote_addrs.upper_bound(remote_key(peer, 0xffff));
      over_limit = static_cast<size_t>(std::distance(first, last)) + 2 > nh->max_remotes_per_peer;
    }
  }

  if (over_limit) {
    RCLCPP_WARN_THROTTLE(
      nh->get_logger(), *nh->get_clock(), 10000,
      "link[%d] peer %u has too many remote addresses (max_remotes_per_peer), "
      "%d.%d is not learned", this->id, peer, msg->sysid, msg->compid);
  } else if (trusted && msg->sysid != 0 && slot.load(std::memory_order_relaxed) != seen) {
    std::unique_lock<std::shared_mutex> lock(this->remote_addrs_mutex);
    slot.store(seen, std::memory_order_relaxed);

    // save source addr to remote_addrs
    new_sysid_addr = this->remote_addrs.emplace(sysid_addr).second;
    new_sysid_compid_addr = this->remote_addrs.emplace(sysid_compid_addr).second;

    // and delete it from stale_addrs
    this->stale_addrs.erase(sysid_addr);
    this->stale_addrs.erase(sysid_compid_addr);
  }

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
  auto link_ = get_link();
  return link_ && link_->is_open();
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
      this->url, 1, mavconn::MAV_COMP_ID_UDP_BRIDGE, nh->get_shared_io(),
      nh->get_signing_defaults());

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

    this->idle_peers.clear();
    // peer ids start over with the new link
    this->forget_peers();
    {
      std::lock_guard<std::mutex> lock(tx_mutex);
      this->link = new_link;
    }
    this->routes_changed();
    new_link->connect(mavconn::MAVConnInterface::ReceivedCb());
  } catch (mavconn::DeviceError & ex) {
    return {false, ex.what()};
  }

  return {true, ""};
}

void MAVConnEndpoint::close()
{
  mavconn::MAVConnInterface::Ptr old;
  {
    std::lock_guard<std::mutex> lock(tx_mutex);
    old.swap(this->link);
  }
  if (!old) {
    return;
  }

  // The link is closed here. Its memory goes when the last route index that
  // refers to it does, which is the next message of each routing thread.
  old->close();
  this->forget_peers();
}

bool MAVConnEndpoint::has_signing_enabled()
{
  auto link_ = get_link();
  return link_ && link_->is_signing_enabled();
}

void MAVConnEndpoint::send_message(
  const mavlink_message_t * msg, const Framing framing,
  const std::string & from_frame_id [[maybe_unused]], peer_t peer)
{
  if (auto link_ = get_link()) {
    if (framing != Framing::ok && link_->is_signing_enabled()) {
      return;
    }
    link_->send_message_to_ignore_drop(peer, msg);
  }
}

void MAVConnEndpoint::send_message_via(
  const std::shared_ptr<void> & handle,
  const mavlink_message_t * msg, const Framing framing,
  const std::string & from_frame_id [[maybe_unused]], peer_t peer)
{
  // the handle is the link as tx_handle() gave it; none if it was closed then
  if (auto * link_ = static_cast<mavconn::MAVConnInterface *>(handle.get())) {
    if (framing != Framing::ok && link_->is_signing_enabled()) {
      return;
    }
    link_->send_message_to_ignore_drop(peer, msg);
  }
}

void MAVConnEndpoint::drop_idle_peers()
{
  auto link_ = get_link();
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
  auto link_ = get_link();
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
  stat.addf("Tx dropped messages", "%zu", iostat.tx_dropped_msgs);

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
  std::lock_guard<std::mutex> lock(tx_mutex);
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
    auto new_source =
      nh->create_publisher<mavros_msgs::msg::Mavlink>(
      utils::format(
        "%s/%s", this->url.c_str(),
        "mavlink_source"), qos);
    auto new_sink = nh->create_subscription<mavros_msgs::msg::Mavlink>(
      utils::format("%s/%s", this->url.c_str(), "mavlink_sink"), qos,
      std::bind(&ROSEndpoint::ros_recv_message, this, std::placeholders::_1));

    {
      std::lock_guard<std::mutex> lock(tx_mutex);
      this->source = new_source;
      this->sink = new_sink;
    }
    this->routes_changed();
  } catch (rclcpp::exceptions::InvalidTopicNameError & ex) {
    return {false, ex.what()};
  }

  return {true, ""};
}

void ROSEndpoint::close()
{
  {
    std::lock_guard<std::mutex> lock(tx_mutex);
    this->source.reset();
    this->sink.reset();
  }
  this->routes_changed();
}

void ROSEndpoint::send_message(
  const mavlink_message_t * msg, const Framing framing,
  const std::string & from_frame_id, peer_t peer [[maybe_unused]])
{
  decltype(source) pub;
  {
    std::lock_guard<std::mutex> lock(tx_mutex);
    pub = this->source;
  }
  publish(pub.get(), msg, framing, from_frame_id);
}

void ROSEndpoint::send_message_via(
  const std::shared_ptr<void> & handle,
  const mavlink_message_t * msg, const Framing framing,
  const std::string & from_frame_id, peer_t peer [[maybe_unused]])
{
  // the handle is the publisher as tx_handle() gave it
  publish(
    static_cast<rclcpp::Publisher<mavros_msgs::msg::Mavlink> *>(handle.get()),
    msg, framing, from_frame_id);
}

void ROSEndpoint::publish(
  rclcpp::Publisher<mavros_msgs::msg::Mavlink> * pub,
  const mavlink_message_t * msg, const Framing framing, const std::string & from_frame_id)
{
  rcpputils::assert_true(msg, "msg not null");

  // don't fail if endpoint closed
  if (!pub) {
    return;
  }

  auto * nh = this->parent;
  if (!nh) {
    return;
  }

  // NOTE(vooon): unique_ptr publish so intra-process subscribers (the UAS)
  // get the buffer without a copy.
  auto rmsg = std::make_unique<mavros_msgs::msg::Mavlink>();
  auto ok = mavros_msgs::mavlink::convert(*msg, *rmsg, utils::enum_value(framing));

  rmsg->header.stamp = nh->now();
  rmsg->header.frame_id = from_frame_id;

  if (ok) {
    pub->publish(std::move(rmsg));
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
