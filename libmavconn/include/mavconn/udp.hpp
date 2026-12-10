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
#include <vector>

#include <asio.hpp>
#include <mavconn/interface.hpp>
#include <mavconn/io_context_runner.hpp>
#include <mavconn/msgbuffer.hpp>

namespace mavconn
{

/**
 * @brief UDP interface
 *
 * One socket serves several remotes, much like a TCP server serves the clients
 * it accepted. Every remote has its own receive parser, and outgoing messages
 * are sent to all of them:
 *
 * - the remote given in the URL is always a destination;
 * - a sender becomes a remote once it delivers a valid MAVLink frame in a
 *   single datagram (a signed one, if signing is set up). It is added next to
 *   the remotes already known, it does not replace them;
 * - at most MAX_REMOTES senders are kept, further ones are ignored. A remote
 *   that stayed silent for REMOTE_TIMEOUT is forgotten, except for the most
 *   recently heard one;
 * - in broadcast mode the broadcast address is used while no remote is known,
 *   in permanent broadcast mode it is the only destination.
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

  //! Maximum number of remotes learned from incoming traffic.
  static constexpr size_t MAX_REMOTES = 16;
  //! A learned remote silent for that long is forgotten.
  static constexpr std::chrono::seconds REMOTE_TIMEOUT {30};
  //! With the table full, a new sender may replace a remote silent for that long.
  static constexpr std::chrono::seconds REMOTE_EVICT_MIN_IDLE {5};

  /**
   * @param[id] bind_host    bind host
   * @param[id] bind_port    bind port
   * @param[id] remote_host  remote host (optional)
   * @param[id] remote_port  remote port (optional)
   * @param[id] shared_io    optional external io_context. If provided, caller owns
   *                         its execution/threading lifecycle.
   */
  MAVConnUDP(
    uint8_t system_id = 1, uint8_t component_id = MAV_COMP_ID_UDP_BRIDGE,
    std::string bind_host = DEFAULT_BIND_HOST, uint16_t bind_port = DEFAULT_BIND_PORT,
    std::string remote_host = DEFAULT_REMOTE_HOST,
    uint16_t remote_port = DEFAULT_REMOTE_PORT,
    asio::io_context * shared_io = nullptr);

  virtual ~MAVConnUDP();

  void connect(
    const ReceivedCb & cb_handle_message,
    const ClosedCb & cb_handle_closed_port = ClosedCb()) override;
  void close() override;

  void send_message(const mavlink::mavlink_message_t * message) override;
  void send_message(const mavlink::Message & message, const uint8_t source_compid) override;
  void send_bytes(const uint8_t * bytes, size_t length) override;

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

  asio::ip::udp::socket socket;
  asio::ip::udp::endpoint recv_ep;      //!< sender of the datagram in rx_buf
  asio::ip::udp::endpoint broadcast_ep;
  asio::ip::udp::endpoint bind_ep;

  //! Guards remotes, tx_q and tx_targets.
  std::mutex mutex;
  std::vector<std::shared_ptr<Remote>> remotes;
  steady_clock::time_point last_prune;
  //! Cheap check for the senders: is there anyone to send to?
  std::atomic<bool> has_targets;

  std::atomic<bool> tx_in_progress;
  std::deque<MsgBuffer> tx_q;
  //! Destinations of the datagram at the head of tx_q and the next one to use.
  std::vector<asio::ip::udp::endpoint> tx_targets;
  size_t tx_target_idx;
  size_t tx_error_count;
  //! A UDP read returns one whole datagram and drops what does not fit.
  std::array<uint8_t, 65536> rx_buf;

  void do_recvfrom();
  void do_sendto();
  void handle_datagram(size_t bytes_received);

  //! Queue a buffer and start the send chain if it is idle.
  template<typename ... Args>
  void enqueue(const char * who, Args && ... args);

  std::shared_ptr<Remote> find_remote_locked(const asio::ip::udp::endpoint & ep);
  std::shared_ptr<Remote> add_remote(
    const asio::ip::udp::endpoint & ep, steady_clock::time_point now);
  void prune_remotes_locked(steady_clock::time_point now);
  void build_targets_locked(std::vector<asio::ip::udp::endpoint> & targets);
  void update_has_targets_locked();

  /**
   * Stop io_context.
   */
  void stop();
};

}  // namespace mavconn

#endif  // MAVCONN__UDP_HPP_
