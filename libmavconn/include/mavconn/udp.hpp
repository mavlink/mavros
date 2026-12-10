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
 * @file mavconn_udp.h
 * @author Vladimir Ermakov <vooon341@gmail.com>
 *
 * @addtogroup mavconn
 * @{
 */

#pragma once
#ifndef MAVCONN__UDP_HPP_
#define MAVCONN__UDP_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <asio.hpp>
#include <mavconn/inline_vector.hpp>
#include <mavconn/interface.hpp>
#include <mavconn/io_context_runner.hpp>
#include <mavconn/msgbuffer.hpp>

namespace mavconn
{

/**
 * @brief UDP interface
 *
 * One socket serves several remotes, much like a TCP server serves the clients
 * it accepted. Every remote is a peer with its own receive parser:
 *
 * - the remote given in the URL is a fixed peer;
 * - a sender becomes a peer once it delivers a valid MAVLink frame in a
 *   single datagram (a signed one, if signing is set up). It is added next to
 *   the peers already known, it does not replace them;
 * - at most max_peers senders are kept, further ones are ignored unless one
 *   of the kept went silent. The link does not time peers out by itself, the
 *   user (router) does with drop_peer();
 * - a message for PEER_ANY goes to every peer. In broadcast mode it goes to
 *   the broadcast address while no peer is known, in permanent broadcast mode
 *   that is the only destination.
 *
 * @note IPv4 only
 */
class MAVConnUDP : public MAVConnInterface,
  public std::enable_shared_from_this<MAVConnUDP>
{
public:
  static constexpr auto DEFAULT_BIND_HOST = "localhost";
  static constexpr auto DEFAULT_BIND_PORT = 14555;
  static constexpr auto DEFAULT_REMOTE_HOST = "";
  static constexpr auto DEFAULT_REMOTE_PORT = 14550;
  //! Markers for broadcast modes. Not valid domain names.
  static constexpr auto BROADCAST_REMOTE_HOST = "***i want broadcast***";
  static constexpr auto PERMANENT_BROADCAST_REMOTE_HOST = "***permanent broadcast***";

  /**
   * Default limit of remotes learned from incoming traffic.
   *
   * There has to be a limit: every datagram with a valid frame from a new
   * address, which is trivial to forge, would otherwise add state and one
   * more destination for each outgoing message.
   */
  static constexpr size_t DEFAULT_MAX_PEERS = 16;
  /**
   * Largest datagram payload made by batching: the IPv6 minimum MTU of 1280
   * less the IPv6 and UDP headers, which passes any path unfragmented.
   */
  static constexpr size_t MAX_BATCH_SIZE = 1232;
  //! Datagrams taken from the socket in one go before other handlers run.
  static constexpr int RX_BURST = 32;
  //! Destinations of one message kept without a heap allocation.
  static constexpr size_t INLINE_TARGETS = 8;
  //! With the table full, a new sender may replace a remote silent for that long.
  static constexpr std::chrono::seconds REMOTE_EVICT_MIN_IDLE {5};

  /**
   * @param[id] bind_host    bind host
   * @param[id] bind_port    bind port
   * @param[id] remote_host  remote host (optional)
   * @param[id] remote_port  remote port (optional)
   * @param[id] shared_io    optional external io_context. If provided, caller owns
   *                         its execution/threading lifecycle.
   * @param[in] max_peers    limit of remotes learned from incoming traffic,
   *                         the remote given here does not count
   * @param[in] batch_size   0: one message per datagram. Otherwise messages
   *                         waiting in the queue for the same destination are
   *                         sent together, up to that many bytes per datagram
   *                         (at most MAX_BATCH_SIZE). Nothing is held back to
   *                         fill a datagram.
   */
  MAVConnUDP(
    uint8_t system_id = 1, uint8_t component_id = MAV_COMP_ID_UDP_BRIDGE,
    std::string bind_host = DEFAULT_BIND_HOST, uint16_t bind_port = DEFAULT_BIND_PORT,
    std::string remote_host = DEFAULT_REMOTE_HOST,
    uint16_t remote_port = DEFAULT_REMOTE_PORT,
    asio::io_context * shared_io = nullptr,
    size_t max_peers = DEFAULT_MAX_PEERS,
    size_t batch_size = 0);

  virtual ~MAVConnUDP();

  void connect(
    const ReceivedCb & cb_handle_message,
    const ClosedCb & cb_handle_closed_port = ClosedCb()) override;
  void close() override;

  void send_message(const mavlink::mavlink_message_t * message) override;
  void send_message(const mavlink::Message & message, const uint8_t source_compid) override;
  void send_bytes(const uint8_t * bytes, size_t length) override;

  void send_message_to(PeerId peer, const mavlink::mavlink_message_t * message) override;
  void drop_peer(PeerId peer) override;
  [[nodiscard]] std::vector<PeerInfo> get_peers() override;

  //! Received packets are counted over all peers.
  mavlink::mavlink_status_t get_status() override;

  [[nodiscard]] inline bool is_open() override
  {
    return socket.is_open();
  }

  //! Addresses the link currently sends to.
  [[nodiscard]] std::vector<std::string> get_remote_endpoints();

private:
  using steady_clock = std::chrono::steady_clock;

  //! One peer of the socket.
  struct Remote
  {
    PeerId id;
    asio::ip::udp::endpoint ep;
    RxParser parser;                    //!< used by the receive chain only
    steady_clock::time_point last_rx;
    bool fixed;                         //!< given in the URL, never forgotten
    bool heard;                         //!< at least one datagram received
  };

  IoContextRunner io_runner;
  asio::io_context & io_context;
  bool permanent_broadcast;
  bool broadcast_discovery;
  const size_t max_peers;
  const size_t batch_size;

  asio::ip::udp::socket socket;
  asio::ip::udp::endpoint recv_ep;      //!< sender of the datagram in rx_buf
  asio::ip::udp::endpoint broadcast_ep;
  asio::ip::udp::endpoint bind_ep;

  //! Guards remotes, tx_q and tx_targets.
  std::mutex mutex;
  std::vector<std::shared_ptr<Remote>> remotes;
  PeerId last_peer_id;
  //! Packets received from the peers that are gone.
  uint16_t gone_rx_success_count;
  //! Cheap check for the senders: is there anyone to send to?
  std::atomic<bool> has_targets;

  std::atomic<bool> tx_in_progress;
  struct TxItem
  {
    template<typename ... Args>
    explicit TxItem(PeerId peer_, Args && ... args)
    : peer(peer_), buf(std::forward<Args>(args)...)
    {}

    PeerId peer;
    MsgBuffer buf;
    //! Targets before that one have got the datagram already, see enqueue().
    size_t first_target {0};
  };
  std::deque<TxItem> tx_q;      //!< messages waiting
  //! Messages of the datagram being sent, taken from the head of tx_q.
  std::vector<TxItem> tx_flight;
  //! Destinations of the datagram being sent and the next one to use.
  using TargetList = utils::InlineVector<asio::ip::udp::endpoint, INLINE_TARGETS>;
  TargetList tx_targets;
  size_t tx_target_idx;
  //! tx_flight, tx_targets and tx_bufs are set: a datagram is being sent.
  bool tx_head_ready;
  //! Targets of a datagram sent without the queue.
  TargetList tx_now_targets;
  std::vector<asio::const_buffer> tx_bufs;
  size_t tx_error_count;
  //! A UDP read returns one whole datagram and drops what does not fit.
  std::array<uint8_t, 65536> rx_buf;

  void do_recvfrom();
  void do_sendto();
  void handle_datagram(size_t bytes_received);

  //! Queue a buffer and start the send chain if it is idle.
  template<typename ... Args>
  void enqueue(PeerId peer, Args && ... args);

  std::shared_ptr<Remote> find_remote_locked(const asio::ip::udp::endpoint & ep);
  std::shared_ptr<Remote> add_remote(
    const asio::ip::udp::endpoint & ep, steady_clock::time_point now);
  PeerId next_peer_id_locked();
  void retire_remote_locked(const Remote & remote);
  void build_targets_locked(PeerId peer, TargetList & targets);
  void update_has_targets_locked();

  /**
   * Stop io_context.
   */
  void stop();
};

}  // namespace mavconn

#endif  // MAVCONN__UDP_HPP_
