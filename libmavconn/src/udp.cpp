//
// libmavconn
// Copyright 2013,2014,2015,2016,2021 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//
/**
 * @brief MAVConn UDP link class
 * @file udp.cpp
 * @author Vladimir Ermakov <vooon341@gmail.com>
 *
 * @addtogroup mavconn
 * @{
 */

#include <algorithm>
#if defined(__unix__) || defined(__APPLE__)
#include <sys/socket.h>
#include <sys/types.h>
#endif

#include <cassert>
#include <cerrno>
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "mavconn/console_bridge_compat.hpp"
#include "mavconn/thread_utils.hpp"
#include "mavconn/udp.hpp"

namespace mavconn
{

using asio::buffer;
using asio::error_code;
using asio::io_context;
using asio::ip::udp;
using utils::to_string_ss;
using utils::operator"" _KiB;
using mavlink::mavlink_message_t;

#define PFX "mavconn: udp"
#define PFXd PFX "%zu: "

static bool resolve_address_udp(
  io_context & io, size_t chan, std::string host, unsigned short port,
  udp::endpoint & ep)
{
  error_code ec;

  // an address needs no resolver, and may be IPv6
  const auto literal = asio::ip::make_address(host, ec);
  if (!ec) {
    ep = udp::endpoint(literal, port);
    return true;
  }

  // A name: IPv4 when it has one, as before; IPv6 otherwise.
  udp::resolver resolver(io);
  bool have_v4 = false, have_v6 = false;
  udp::endpoint v6_ep;

  for (const auto & entry : resolver.resolve(host, "", ec)) {
    const udp::endpoint q_ep = entry.endpoint();
    if (q_ep.address().is_v4() && !have_v4) {
      ep = q_ep;
      have_v4 = true;
    } else if (q_ep.address().is_v6() && !have_v6) {
      v6_ep = q_ep;
      have_v6 = true;
    }
  }

  if (ec) {
    CONSOLE_BRIDGE_logWarn(PFXd "resolve error: %s", chan, ec.message().c_str());
    return false;
  }
  if (!have_v4 && !have_v6) {
    return false;
  }
  if (!have_v4) {
    ep = v6_ep;
  }

  ep.port(port);
  CONSOLE_BRIDGE_logDebug(
    PFXd "host %s resolved as %s", chan, host.c_str(), to_string_ss(ep).c_str());
  return true;
}

MAVConnUDP::MAVConnUDP(
  uint8_t system_id, uint8_t component_id,
  std::string bind_host, uint16_t bind_port,
  std::string remote_host, uint16_t remote_port, asio::io_context * shared_io,
  size_t max_peers_, size_t batch_size_)
: MAVConnInterface(system_id, component_id),
  io_runner(shared_io),
  io_context(io_runner.io()),
  permanent_broadcast(false),
  broadcast_discovery(false),
  max_peers(max_peers_),
  batch_size(std::min(batch_size_, MAX_BATCH_SIZE)),
  socket(io_context),
  last_peer_id(PEER_ANY),
  gone_rx_success_count(0),
  has_targets(false),
  tx_in_progress(false),
  tx_q{},
  tx_target_idx(0),
  tx_head_ready(false),
  tx_error_count(0),
  rx_buf{}
{
  using udps = asio::ip::udp::socket;

  if (!resolve_address_udp(io_context, conn_id, bind_host, bind_port, bind_ep)) {
    throw DeviceError("udp: resolve", "Bind address resolve failed");
  }

  CONSOLE_BRIDGE_logInform(PFXd "Bind address: %s", conn_id, to_string_ss(bind_ep).c_str());

  if (remote_host == BROADCAST_REMOTE_HOST || remote_host == PERMANENT_BROADCAST_REMOTE_HOST) {
    if (!bind_ep.address().is_v4()) {
      throw DeviceError("udp", "broadcast needs an IPv4 bind address");
    }
    permanent_broadcast = remote_host == PERMANENT_BROADCAST_REMOTE_HOST;
    broadcast_discovery = !permanent_broadcast;
    broadcast_ep = udp::endpoint(asio::ip::address_v4::broadcast(), remote_port);

    CONSOLE_BRIDGE_logInform(
      PFXd "Remote address: %s", conn_id, to_string_ss(broadcast_ep).c_str());
  } else if (remote_host != "") {
    udp::endpoint remote_ep;

    if (resolve_address_udp(io_context, conn_id, remote_host, remote_port, remote_ep)) {
      if (remote_ep.protocol() != bind_ep.protocol()) {
        throw DeviceError("udp", "bind and remote addresses must both be IPv4 or both IPv6");
      }
      CONSOLE_BRIDGE_logInform(PFXd "Remote address: %s", conn_id, to_string_ss(remote_ep).c_str());

      auto remote = std::make_shared<Remote>();
      remote->id = next_peer_id_locked();
      remote->ep = remote_ep;
      remote->last_rx = steady_clock::now();
      remote->fixed = true;
      remote->heard = false;
      remotes.push_back(std::move(remote));
    } else {
      CONSOLE_BRIDGE_logWarn(PFXd "Remote address resolve failed.", conn_id);
    }
  }

  update_has_targets_locked();

  try {
    socket.open(bind_ep.protocol());

    // set buffer opt. size from QGC
    socket.set_option(udps::reuse_address(true));
    socket.set_option(udps::send_buffer_size(256_KiB));
    socket.set_option(udps::receive_buffer_size(512_KiB));

    socket.bind(bind_ep);

    if (permanent_broadcast || broadcast_discovery) {
      socket.set_option(udps::broadcast(true));
    }
  } catch (asio::system_error & err) {
    throw DeviceError("udp", err);
  }
}

MAVConnUDP::~MAVConnUDP()
{
  close();

  // If the socket already closed and the io_context running
  if (io_runner.owns_thread() && io_runner.is_running()) {
    stop();
  }
}

void MAVConnUDP::connect(
  const ReceivedCb & cb_handle_message,
  const ClosedCb & cb_handle_closed_port)
{
  message_received_cb = cb_handle_message;
  port_closed_cb = cb_handle_closed_port;

  for (const auto & peer : get_peers()) {
    emit_peer_event(peer.id, PeerEvent::opened);
  }

  // give some work to io_context before start
  auto sthis = shared_from_this();
  asio::post(io_context, [sthis]() {sthis->do_recvfrom();});

  if (io_runner.owns_thread()) {
    // run io_context for async io
    io_runner.start(
      [this]() {
        utils::set_this_thread_name("mudp%zu", conn_id);
        try {
          io_context.run();
        } catch (std::exception & ex) {
          CONSOLE_BRIDGE_logError(PFXd "io_context exception: %s", conn_id, ex.what());
        }
      });
  }
}

void MAVConnUDP::stop()
{
  if (!io_runner.owns_thread()) {
    return;
  }

  io_runner.shutdown_owned();
}

void MAVConnUDP::close()
{
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (!is_open()) {
      return;
    }

    socket.cancel();
    socket.close();
  }

  // For owned contexts this is safe from callbacks: shutdown avoids self-join.
  if (io_runner.owns_thread()) {
    stop();
  }

  if (port_closed_cb) {
    port_closed_cb();
  }
}

template<typename ... Args>
void MAVConnUDP::enqueue(PeerId peer, Args && ... args)
{
  bool start_chain = false;
  {
    std::lock_guard<std::mutex> lock(mutex);
    prepare_signing_send();

    size_t first_target = 0;

#if defined(__unix__) || defined(__APPLE__)
    // Fast path: nothing is waiting, so the datagram goes out right here, in
    // the caller's thread, with one system call per target. No queue node, no
    // handler, no wakeup of the io thread. The queue is only for a socket
    // buffer that is full, and for batching.
    if (!tx_in_progress && batch_size == 0 && socket.is_open()) {
      MsgBuffer buf(std::forward<Args>(args)...);

      build_targets_locked(peer, tx_now_targets);
      const size_t count = tx_now_targets.size();
      for (; first_target < count; first_target++) {
        const auto & ep = tx_now_targets[first_target];
        const ssize_t n = ::sendto(
          socket.native_handle(), buf.dpos(), buf.nbytes(), MSG_DONTWAIT | MSG_NOSIGNAL,
          ep.data(), ep.size());
        if (n >= 0) {
          iostat_tx_add(n);
        } else if (errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS) {
          break;    // the rest waits in the queue for the socket
        } else if (tx_error_count++ % 1000 == 0) {
          // The destination may be one we learned from the network. An error
          // for one datagram to one remote is not a reason to take the link down.
          CONSOLE_BRIDGE_logWarn(
            PFXd "sendto: %s, dropping datagram (%zu errors)", conn_id,
            std::strerror(errno), tx_error_count);
        }
      }
      if (first_target >= count) {
        return;
      }

      tx_q.emplace_back(peer, buf);
      tx_q.back().first_target = first_target;
      tx_in_progress = true;
      start_chain = true;
    } else   // NOLINT(readability/braces)
#endif
    {
      // The socket does not keep up. What has waited longest is worth the
      // least: the new message takes its place. The datagram being sent is
      // not in tx_q.
      if (tx_q.size() >= MAX_TXQ_SIZE) {
        tx_q.pop_front();
        iostat_tx_dropped(PFX);
      }

      tx_q.emplace_back(peer, std::forward<Args>(args)...);
      // Only the producer that turns the queue from idle to active posts a send
      // handler; an in-progress chain drains everything enqueued meanwhile.
      if (!tx_in_progress) {
        tx_in_progress = true;
        start_chain = true;
      }
    }
  }
  if (start_chain) {
    auto sthis = shared_from_this();
    asio::post(io_context, [sthis]() {sthis->do_sendto();});
  }
}

void MAVConnUDP::send_bytes(const uint8_t * bytes, size_t length)
{
  if (!is_open()) {
    CONSOLE_BRIDGE_logError(PFXd "send: channel closed!", conn_id);
    return;
  }

  if (!has_targets) {
    CONSOLE_BRIDGE_logDebug(PFXd "send: Remote not known, message dropped.", conn_id);
    return;
  }

  enqueue(PEER_ANY, bytes, length);
}

void MAVConnUDP::send_message(const mavlink_message_t * message)
{
  assert(message != nullptr);

  if (!is_open()) {
    CONSOLE_BRIDGE_logError(PFXd "send: channel closed!", conn_id);
    return;
  }

  if (!has_targets) {
    CONSOLE_BRIDGE_logDebug(PFXd "send: Remote not known, message dropped.", conn_id);
    return;
  }

  log_send(PFX, message);

  enqueue(PEER_ANY, message, get_status_p());
}

void MAVConnUDP::send_message_to(PeerId peer, const mavlink_message_t * message)
{
  assert(message != nullptr);

  if (peer == PEER_ANY) {
    send_message(message);
    return;
  }

  if (!is_open()) {
    CONSOLE_BRIDGE_logError(PFXd "send: channel closed!", conn_id);
    return;
  }

  log_send(PFX, message);

  // whether the peer still exists is checked when the datagram is sent
  enqueue(peer, message, get_status_p());
}

void MAVConnUDP::send_message(const mavlink::Message & message, const uint8_t source_compid)
{
  if (!is_open()) {
    CONSOLE_BRIDGE_logError(PFXd "send: channel closed!", conn_id);
    return;
  }

  if (!has_targets) {
    CONSOLE_BRIDGE_logDebug(PFXd "send: Remote not known, message dropped.", conn_id);
    return;
  }

  log_send_obj(PFX, message);

  enqueue(PEER_ANY, message, get_status_p(), sys_id, source_compid);
}

static inline bool is_transient_udp_error(const asio::error_code & error)
{
  return
    error == asio::error::connection_refused ||
    error == asio::error::network_unreachable ||
    error == asio::error::host_unreachable ||
    error == asio::error::try_again ||
    error == asio::error::would_block;
}

//! An address we may send to after hearing from it.
static inline bool is_acceptable_remote(const udp::endpoint & ep, const udp::endpoint & local)
{
  const auto addr = ep.address();

  // Our own socket: a forged datagram with that source would make the link
  // send everything to itself and receive it again.
  if (ep.port() == local.port() &&
    (addr == local.address() || (local.address().is_unspecified() && addr.is_loopback())))
  {
    return false;
  }

  return ep.port() != 0 &&
         !addr.is_unspecified() &&
         !addr.is_multicast() &&
         addr != asio::ip::address_v4::broadcast();
}

std::shared_ptr<MAVConnUDP::Remote> MAVConnUDP::find_remote_locked(const udp::endpoint & ep)
{
  for (auto & remote : remotes) {
    if (remote->ep == ep) {
      return remote;
    }
  }

  return {};
}

void MAVConnUDP::update_has_targets_locked()
{
  has_targets = permanent_broadcast || broadcast_discovery || !remotes.empty();
}

PeerId MAVConnUDP::next_peer_id_locked()
{
  for (;; ) {
    if (++last_peer_id == PEER_ANY) {
      continue;
    }

    const auto id = last_peer_id;
    const bool used = std::any_of(
      remotes.begin(), remotes.end(),
      [id](const std::shared_ptr<Remote> & remote) {return remote->id == id;});
    if (!used) {
      return id;
    }
  }
}

void MAVConnUDP::build_targets_locked(PeerId peer, TargetList & targets)
{
  targets.clear();

  if (peer != PEER_ANY) {
    for (const auto & remote : remotes) {
      if (remote->id == peer) {
        targets.push_back(remote->ep);
        break;
      }
    }
    return;
  }

  if (permanent_broadcast) {
    targets.push_back(broadcast_ep);
    return;
  }

  for (const auto & remote : remotes) {
    if (remote->fixed || remote->heard) {
      targets.push_back(remote->ep);
    }
  }

  // Keep calling until somebody answers.
  if (targets.empty() && broadcast_discovery) {
    targets.push_back(broadcast_ep);
  }
}

std::shared_ptr<MAVConnUDP::Remote> MAVConnUDP::add_remote(
  const udp::endpoint & ep, steady_clock::time_point now)
{
  PeerId evicted = PEER_ANY;
  std::shared_ptr<Remote> remote;
  {
    std::lock_guard<std::mutex> lock(mutex);

    const auto learned = std::count_if(
    remotes.begin(), remotes.end(),
      [](const std::shared_ptr<Remote> & remote) {return !remote->fixed;});

    if (static_cast<size_t>(learned) >= max_peers) {
    // Make room only at the expense of a remote that went quiet, so that a
    // flood of new senders cannot push out the peers that keep talking.
      auto oldest = remotes.end();
      for (auto it = remotes.begin(); it != remotes.end(); ++it) {
        if (!(*it)->fixed && (oldest == remotes.end() || (*it)->last_rx < (*oldest)->last_rx)) {
          oldest = it;
        }
      }

      if (oldest == remotes.end() || now - (*oldest)->last_rx < REMOTE_EVICT_MIN_IDLE) {
        CONSOLE_BRIDGE_logDebug(
        PFXd "Remote table is full, %s ignored", conn_id, to_string_ss(ep).c_str());
        return {};
      }

      CONSOLE_BRIDGE_logInform(
      PFXd "Remote address %s replaced by %s", conn_id,
      to_string_ss((*oldest)->ep).c_str(), to_string_ss(ep).c_str());
      evicted = (*oldest)->id;
      retire_remote_locked(**oldest);
      remotes.erase(oldest);
    } else {
      CONSOLE_BRIDGE_logInform(PFXd "Remote address: %s", conn_id, to_string_ss(ep).c_str());
    }

    remote = std::make_shared<Remote>();
    remote->id = next_peer_id_locked();
    remote->ep = ep;
    remote->last_rx = now;
    remote->fixed = false;
    remote->heard = true;
    remotes.push_back(remote);

    update_has_targets_locked();
  }

  if (evicted != PEER_ANY) {
    emit_peer_event(evicted, PeerEvent::closed);
  }
  emit_peer_event(remote->id, PeerEvent::opened);

  return remote;
}

void MAVConnUDP::drop_peer(PeerId peer)
{
  {
    std::lock_guard<std::mutex> lock(mutex);

    auto it = std::find_if(
      remotes.begin(), remotes.end(),
      [peer](const std::shared_ptr<Remote> & remote) {return remote->id == peer;});
    if (it == remotes.end() || (*it)->fixed) {
      return;
    }

    CONSOLE_BRIDGE_logInform(
      PFXd "Remote address %s dropped", conn_id, to_string_ss((*it)->ep).c_str());
    retire_remote_locked(**it);
    remotes.erase(it);
    update_has_targets_locked();
  }

  emit_peer_event(peer, PeerEvent::closed);
}

void MAVConnUDP::retire_remote_locked(const Remote & remote)
{
  gone_rx_success_count += remote.parser.status.packet_rx_success_count;
}

mavlink::mavlink_status_t MAVConnUDP::get_status()
{
  // Each peer has its own parser, and the base class only sees the one that
  // parsed last. The counter is read while the receive chain may be updating
  // it, which is fine for statistics.
  auto status = MAVConnInterface::get_status();

  std::lock_guard<std::mutex> lock(mutex);
  auto count = gone_rx_success_count;
  for (const auto & remote : remotes) {
    count += remote->parser.status.packet_rx_success_count;
  }

  status.packet_rx_success_count = count;
  return status;
}

std::vector<PeerInfo> MAVConnUDP::get_peers()
{
  std::lock_guard<std::mutex> lock(mutex);
  std::vector<PeerInfo> ret;

  for (const auto & remote : remotes) {
    ret.push_back(PeerInfo{remote->id, to_string_ss(remote->ep), remote->fixed});
  }

  return ret;
}


void MAVConnUDP::handle_datagram(size_t bytes_received)
{
  const auto now = steady_clock::now();
  const auto sender = recv_ep;

  iostat_rx_add(bytes_received);

  std::shared_ptr<Remote> remote;
  {
    std::lock_guard<std::mutex> lock(mutex);

    remote = find_remote_locked(sender);
    if (remote) {
      remote->last_rx = now;
      remote->heard = true;
    }
  }

  if (remote) {
    parse_buffer(remote->parser, remote->id, PFX, rx_buf.data(), bytes_received);
    return;
  }

  if (!is_acceptable_remote(sender, bind_ep)) {
    CONSOLE_BRIDGE_logDebug(
      PFXd "datagram from %s ignored", conn_id, to_string_ss(sender).c_str());
    return;
  }

  // An unknown sender has to prove that it speaks MAVLink before we start
  // sending to it: a stray or spoofed datagram must not make it a destination.
  // It is added before its first valid frame is emitted, so a reply reaches it.
  // Frames that fail the CRC or signature check are still reported as such,
  // not attributed to any peer.
  RxParser parser;
  parse_buffer(
    parser, PEER_ANY, PFX, rx_buf.data(), bytes_received,
    [&](PeerId & peer) {
      remote = add_remote(sender, now);
      if (!remote) {
        return false;
      }
      peer = remote->id;
      return true;
    });

  if (remote) {
    remote->parser = parser;
  }
}

void MAVConnUDP::do_recvfrom()
{
  std::lock_guard<std::mutex> lock(mutex);
  if (!is_open()) {
    return;
  }

  auto sthis = shared_from_this();

#if defined(__unix__) || defined(__APPLE__)
  // Wait until the socket is readable, then take all that is there: one trip
  // through the reactor per burst of datagrams, not one per datagram.
  socket.async_wait(
    udp::socket::wait_read,
    [sthis](error_code error) {
      if (error) {
        if (error == asio::error::operation_aborted || !sthis->is_open()) {
          return;
        }
        CONSOLE_BRIDGE_logError(PFXd "receive: %s", sthis->conn_id, error.message().c_str());
        sthis->close();
        return;
      }

      // bounded, so that other links on a shared io thread get their turn
      for (int i = 0; i < RX_BURST; i++) {
        ssize_t n;
        int err;
        {
          // close() runs under the same mutex: the descriptor stays ours
          std::lock_guard<std::mutex> lock(sthis->mutex);
          if (!sthis->socket.is_open()) {
            return;
          }

          sthis->recv_ep = udp::endpoint();
          sthis->recv_ep.resize(sthis->recv_ep.capacity());
          socklen_t addr_len = sthis->recv_ep.capacity();
          n = ::recvfrom(
            sthis->socket.native_handle(), sthis->rx_buf.data(), sthis->rx_buf.size(),
            MSG_DONTWAIT, sthis->recv_ep.data(), &addr_len);
          err = errno;
          if (n >= 0) {
            sthis->recv_ep.resize(addr_len);
          }
        }

        if (n >= 0) {
          sthis->handle_datagram(n);
        } else if (err == EAGAIN || err == EWOULDBLOCK) {
          break;
        } else if (err == EBADF || err == ENOTSOCK) {
          return;
        } else if (err != EINTR) {
          // ICMP errors of earlier sends are reported here; the link goes on
          CONSOLE_BRIDGE_logDebug(
            PFXd "receive: %s, continuing", sthis->conn_id, std::strerror(err));
        }
      }

      sthis->do_recvfrom();
    });
#else
  socket.async_receive_from(
    buffer(rx_buf),
    recv_ep,
    [sthis](error_code error, size_t bytes_transferred) {
      if (error) {
        if (error == asio::error::operation_aborted || !sthis->is_open()) {
          return;
        }
        if (is_transient_udp_error(error)) {
          CONSOLE_BRIDGE_logDebug(
            PFXd "receive transient error: %s, continuing",
            sthis->conn_id, error.message().c_str());
          sthis->do_recvfrom();
          return;
        }
        CONSOLE_BRIDGE_logError(PFXd "receive: %s", sthis->conn_id, error.message().c_str());
        sthis->close();
        return;
      }

      sthis->handle_datagram(bytes_transferred);
      sthis->do_recvfrom();
    });
#endif
}

void MAVConnUDP::do_sendto()
{
  std::lock_guard<std::mutex> lock(mutex);

  // tx_flight is the datagram being sent, to one target after another. It is
  // taken out of tx_q, which may drop its head in the meantime.
  while (!tx_head_ready) {
    if (!is_open() || tx_q.empty()) {
      tx_in_progress = false;
      return;
    }

    const PeerId peer = tx_q.front().peer;
    build_targets_locked(peer, tx_targets);
    // some of the targets may have got it already, see enqueue()
    tx_target_idx = tx_q.front().first_target;
    if (tx_target_idx >= tx_targets.size()) {
      // nobody to send that one to
      tx_q.pop_front();
      continue;
    }

    // The datagram is put together once and goes to each target unchanged.
    // Batching takes what is already waiting for the same destination: under
    // load that saves a system call and the IP/UDP headers per message, and an
    // idle link sends each message at once as before.
    size_t total = 0;
    tx_flight.clear();
    while (!tx_q.empty()) {
      auto & item = tx_q.front();
      const size_t nbytes = item.buf.nbytes();
      if (!tx_flight.empty() &&
        (item.peer != peer || item.first_target != 0 || total + nbytes > batch_size))
      {
        break;
      }
      tx_flight.push_back(item);
      tx_q.pop_front();
      total += nbytes;
    }

    tx_bufs.clear();
    for (auto & item : tx_flight) {
      tx_bufs.emplace_back(item.buf.dpos(), item.buf.nbytes());
    }
    tx_head_ready = true;
  }

  if (!is_open()) {
    tx_in_progress = false;
    return;
  }

  tx_in_progress = true;
  auto sthis = shared_from_this();
  socket.async_send_to(
    tx_bufs,
    tx_targets[tx_target_idx],
    [sthis](error_code error, size_t bytes_transferred) {
      if (error) {
        if (error == asio::error::operation_aborted || !sthis->is_open()) {
          return;
        }
        if (error == asio::error::bad_descriptor || error == asio::error::not_socket) {
          CONSOLE_BRIDGE_logError(PFXd "sendto: %s", sthis->conn_id, error.message().c_str());
          sthis->close();
          return;
        }

        // The destination may be one we learned from the network. An error for
        // one datagram to one remote is not a reason to take the link down.
        if (sthis->tx_error_count++ % 1000 == 0) {
          CONSOLE_BRIDGE_logWarn(
            PFXd "sendto: %s, dropping datagram (%zu errors)", sthis->conn_id,
            error.message().c_str(), sthis->tx_error_count);
        }
      } else {
        sthis->iostat_tx_add(bytes_transferred);
      }

      {
        std::lock_guard<std::mutex> lock(sthis->mutex);

        // A datagram is sent whole or not at all, move on to the next remote.
        if (++sthis->tx_target_idx >= sthis->tx_targets.size()) {
          sthis->tx_flight.clear();
          sthis->tx_target_idx = 0;
          sthis->tx_head_ready = false;
        }
      }

      sthis->do_sendto();
    });
}

std::vector<std::string> MAVConnUDP::get_remote_endpoints()
{
  std::lock_guard<std::mutex> lock(mutex);
  TargetList targets;
  std::vector<std::string> ret;

  build_targets_locked(PEER_ANY, targets);
  for (const auto & ep : targets) {
    ret.push_back(to_string_ss(ep));
  }

  return ret;
}

}  // namespace mavconn
