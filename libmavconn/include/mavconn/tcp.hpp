//
// libmavconn
// Copyright 2014,2015,2016,2021 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//
/**
 * @brief MAVConn TCP link classes
 * @file mavconn_tcp.h
 * @author Vladimir Ermakov <vooon341@gmail.com>
 *
 * @addtogroup mavconn
 * @{
 */

#pragma once
#ifndef MAVCONN__TCP_HPP_
#define MAVCONN__TCP_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstring>
#include <deque>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <asio.hpp>
#include <mavconn/inline_vector.hpp>
#include <mavconn/interface.hpp>
#include <mavconn/io_context_runner.hpp>
#include <mavconn/msgbuffer.hpp>

namespace mavconn
{

namespace detail
{
class Stream;
class TlsContext;
struct IoCallback;
}  // namespace detail

namespace ws
{
class Decoder;
}  // namespace ws

/**
 * @brief What runs on top of the TCP connection
 */
struct TCPOptions
{
  //! WebSocket (RFC 6455): MAVLink bytes in binary frames.
  bool websocket {false};
  //! TLS under it. Requires libmavconn built with OpenSSL.
  bool tls {false};
  //! WebSocket client: request path.
  std::string path {"/"};

  //! Certificate chain file (PEM). Server: required. Client: optional.
  std::string tls_cert {};
  //! Private key file (PEM) for tls_cert.
  std::string tls_key {};
  //! CA file (PEM). Client: verifies the server with it instead of the system
  //! store. Server: requires clients to present a certificate signed by it.
  std::string tls_ca {};
  //! Client: verify the server certificate and host name.
  bool tls_verify {true};
  //! Client: name to verify the server certificate against and to send as
  //! SNI, when it is not the host of the URL (connecting by address).
  std::string tls_server_name;
  //! Server: clients must present a certificate signed by tls_ca.
  bool tls_verify_client {false};

  //! Server: connections above that number are closed right after accept.
  size_t max_peers {DEFAULT_MAX_PEERS};

  /**
   * Default limit of clients of a server. There has to be one: each client
   * costs a socket and buffers, and gets a copy of every broadcast.
   */
  static constexpr size_t DEFAULT_MAX_PEERS = 64;
};

/**
 * @brief TCP client interface, optionally WebSocket and TLS
 *
 * The client keeps the link up: it connects in background, and connects again
 * with a growing delay when the connection fails or drops. Messages sent
 * while there is no connection are dropped. The (only) peer PEER_ANY is
 * reported opened / closed as the connection comes and goes.
 *
 * @note IPv4 only
 */
class MAVConnTCPClient : public MAVConnInterface,
  public std::enable_shared_from_this<MAVConnTCPClient>
{
public:
  static constexpr auto DEFAULT_SERVER_HOST = "localhost";
  static constexpr auto DEFAULT_SERVER_PORT = 5760;

  //! First delay before connecting again, doubled up to RECONNECT_DELAY_MAX.
  static constexpr std::chrono::milliseconds RECONNECT_DELAY_MIN {1000};
  static constexpr std::chrono::milliseconds RECONNECT_DELAY_MAX {30000};
  //! A connection that lasted that long starts the delay over.
  static constexpr std::chrono::milliseconds RECONNECT_STABLE_TIME {10000};
  //! Control frames (pong, close) that may wait to be sent.
  static constexpr size_t MAX_CONTROL_QUEUE = 16;
  //! Time for connect, TLS and WebSocket handshakes together.
  static constexpr std::chrono::milliseconds HANDSHAKE_TIMEOUT {10000};

  /**
   * Create generic TCP client (connect to the server)
   * @param[id] server_addr    remote host
   * @param[id] server_port    remote port
   * @param[id] shared_io      optional external io_context. If provided, caller owns
   *                           its execution/threading lifecycle.
   * @param[in] options        WebSocket / TLS on top of the connection
   *
   * @throws DeviceError  if TLS is asked for and cannot be set up
   */
  MAVConnTCPClient(
    uint8_t system_id = 1, uint8_t component_id = MAV_COMP_ID_UDP_BRIDGE,
    std::string server_host = DEFAULT_SERVER_HOST,
    uint16_t server_port = DEFAULT_SERVER_PORT,
    asio::io_context * shared_io = nullptr,
    const TCPOptions & options = TCPOptions());

  /**
   * Special client variation for use in MAVConnTCPServer:
   * an accepted connection, which is not established again when it drops.
   */
  MAVConnTCPClient(
    uint8_t system_id, uint8_t component_id,
    asio::io_context & server_io,
    std::shared_ptr<detail::Stream> accepted_stream,
    const TCPOptions & options);

  virtual ~MAVConnTCPClient();

  void connect(
    const ReceivedCb & cb_handle_message,
    const ClosedCb & cb_handle_closed_port = ClosedCb()) override;
  void close() override;

  void send_message(const mavlink::mavlink_message_t * message) override;
  void send_message(const mavlink::Message & message, const uint8_t source_compid) override;
  void send_bytes(const uint8_t * bytes, size_t length) override;

  [[nodiscard]] inline bool is_open() override
  {
    return !closed;
  }

  [[nodiscard]] inline bool is_connected() override
  {
    return connected;
  }

  [[nodiscard]] std::vector<PeerInfo> get_peers() override;

private:
  friend class MAVConnTCPServer;
  struct WsSink;
  friend struct WsSink;

  IoContextRunner io_runner;
  asio::io_context & io_context;

  const bool accepted;
  const TCPOptions options;
  std::string server_host;
  uint16_t server_port;
  std::string remote_name;      //!< for logs and diagnostics

  std::shared_ptr<detail::TlsContext> tls_context;
  asio::ip::tcp::resolver resolver;
  asio::steady_timer timer;

  std::atomic<bool> is_destroying;
  std::atomic<bool> closed;
  std::atomic<bool> connected;

  //! Guards stream, the queues and everything that starts an operation.
  std::mutex mutex;
  std::shared_ptr<detail::Stream> stream;
  //! Connection attempt number. Completions of older attempts are ignored.
  uint32_t generation;
  std::chrono::milliseconds reconnect_delay;
  std::chrono::steady_clock::time_point connected_at;
  //! An accepted client whose send queue filled up is being disconnected.
  std::atomic<bool> tx_overflow {false};

  bool tx_in_progress;
  bool tx_is_control;
  std::deque<MsgBuffer> tx_q;   //!< messages waiting
  MsgBuffer tx_buf;             //!< the message being written
  std::deque<std::vector<uint8_t>> tx_control_q;   //!< handshake and control frames
  std::array<uint8_t, 14> tx_header;
  std::array<uint8_t, 2048> rx_buf;

  // WebSocket
  std::string ws_handshake;
  std::string ws_key;
  std::unique_ptr<ws::Decoder> ws_decoder;
  bool ws_close_after_flush;

  template<void (MAVConnTCPClient::* Method)(asio::error_code, size_t)>
  detail::IoCallback make_cb();

  void start_connect();
  void start_accepted();
  void start_handshake();
  void on_tls_handshake(asio::error_code ec, size_t);
  void on_ws_handshake_read(asio::error_code ec, size_t bytes);
  void on_ready();

  void do_recv();
  void on_read(asio::error_code ec, size_t bytes);
  void process_rx(uint8_t * data, size_t bytes);
  void do_send();
  void on_written(asio::error_code ec, size_t bytes);
  void send_control(std::vector<uint8_t> && data);

  template<typename ... Args>
  void enqueue(Args && ... args);

  //! The connection (attempt) is over: connect again, or finish if accepted.
  void fail(const std::string & reason);
  void teardown();
  //! close() for the server, which already runs where teardown is safe.
  void close_from_server();

  /**
   * Stop io_context.
   */
  void stop();
};

/**
 * @brief TCP server interface, optionally WebSocket and TLS
 *
 * Every accepted client is a peer of the link.
 *
 * @note IPv4 only
 */
class MAVConnTCPServer : public MAVConnInterface,
  public std::enable_shared_from_this<MAVConnTCPServer>
{
public:
  static constexpr auto DEFAULT_BIND_HOST = "localhost";
  static constexpr auto DEFAULT_BIND_PORT = 5760;
  //! Clients sent to without a heap allocation.
  static constexpr size_t INLINE_CLIENTS = 8;

  /**
   * @param[id] server_addr    bind host
   * @param[id] server_port    bind port
   * @param[id] shared_io      optional external io_context. If provided, caller owns
   *                           its execution/threading lifecycle.
   * @param[in] options        WebSocket / TLS on top of the connections
   *
   * @throws DeviceError  on bind error, or if TLS cannot be set up
   */
  MAVConnTCPServer(
    uint8_t system_id = 1, uint8_t component_id = MAV_COMP_ID_UDP_BRIDGE,
    std::string bind_host = DEFAULT_BIND_HOST, uint16_t bind_port = DEFAULT_BIND_PORT,
    asio::io_context * shared_io = nullptr,
    const TCPOptions & options = TCPOptions());
  virtual ~MAVConnTCPServer();

  void connect(
    const ReceivedCb & cb_handle_message,
    const ClosedCb & cb_handle_closed_port = ClosedCb()) override;
  void close() override;

  void send_message(const mavlink::mavlink_message_t * message) override;
  void send_message(const mavlink::Message & message, const uint8_t source_compid) override;
  void send_bytes(const uint8_t * bytes, size_t length) override;

  void send_message_to(PeerId peer, const mavlink::mavlink_message_t * message) override;
  [[nodiscard]] std::vector<PeerInfo> get_peers() override;

  mavlink::mavlink_status_t get_status() override;
  IOStat get_iostat() override;
  [[nodiscard]] inline bool is_open() override
  {
    return !closed;
  }

private:
  struct Client
  {
    PeerId id;
    std::shared_ptr<MAVConnTCPClient> link;
    bool opened;      //!< handshakes are done, the peer was announced
  };

  IoContextRunner io_runner;
  asio::io_context & io_context;

  asio::ip::tcp::acceptor acceptor;
  asio::ip::tcp::endpoint bind_ep;
  asio::steady_timer accept_timer;
  const TCPOptions options;
  std::shared_ptr<detail::TlsContext> tls_context;

  std::atomic<bool> is_destroying;
  std::atomic<bool> closed;

  std::mutex mutex;
  std::list<Client> client_list;
  PeerId last_peer_id;

  void do_accept();
  void teardown();
  using ClientList = utils::InlineVector<std::shared_ptr<MAVConnTCPClient>, INLINE_CLIENTS>;
  ClientList get_clients();
  PeerId next_peer_id_locked();

  // client slots
  void client_opened(PeerId id);
  void client_closed(PeerId id);
};

}  // namespace mavconn

#endif  // MAVCONN__TCP_HPP_
