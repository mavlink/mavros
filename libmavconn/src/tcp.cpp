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
 * @file tcp.cpp
 * @author Vladimir Ermakov <vooon341@gmail.com>
 *
 * @addtogroup mavconn
 * @{
 */

#if defined(__linux__)
#include <netinet/in.h>
#include <netinet/tcp.h>
#endif
#if defined(__unix__) || defined(__APPLE__)
#include <sys/socket.h>
#include <sys/uio.h>
#endif

#include <algorithm>
#include <cassert>
#include <future>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mavconn/console_bridge_compat.hpp"
#include "mavconn/tcp.hpp"
#include "mavconn/thread_utils.hpp"
#include "stream.hpp"
#include "ws.hpp"

namespace mavconn
{

using asio::buffer;
using asio::error_code;
using asio::io_context;
using asio::ip::tcp;
using detail::IoCallback;
using mavlink::mavlink_message_t;
using mavlink::mavlink_status_t;
using utils::to_string_ss;

#define PFX "mavconn: tcp"
#define PFXd PFX "%zu: "

static bool resolve_address_tcp(
  io_context & io, size_t chan, std::string host, uint16_t port,
  tcp::endpoint & ep)
{
  error_code ec;

  // an address needs no resolver, and may be IPv6
  const auto literal = asio::ip::make_address(host, ec);
  if (!ec) {
    ep = tcp::endpoint(literal, port);
    return true;
  }

  // A name: IPv4 when it has one, as before; IPv6 otherwise.
  tcp::resolver resolver(io);
  bool have_v4 = false, have_v6 = false;
  tcp::endpoint v6_ep;

  for (const auto & entry : resolver.resolve(host, "", ec)) {
    const tcp::endpoint q_ep = entry.endpoint();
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

//! host:port as it goes into a URL or a Host header, [host]:port for IPv6
static std::string host_port(const std::string & host, uint16_t port)
{
  if (host.find(':') != std::string::npos) {
    return "[" + host + "]:" + std::to_string(port);
  }
  return host + ":" + std::to_string(port);
}

/**
 * Options of a connected socket. All of them are best effort.
 *
 * - no delay: MAVLink messages are small and should not wait for more data;
 * - keepalive: a peer that vanished without closing (power, cable, NAT) is
 *   noticed in about half a minute instead of the kernel's 15 or more. That
 *   is what makes a client reconnect and a server free the slot.
 */
static void tune_socket(tcp::socket & socket)
{
  error_code ec;

  socket.set_option(tcp::no_delay(true), ec);
  socket.set_option(asio::socket_base::keep_alive(true), ec);

#if defined(__linux__)
  const int fd = socket.native_handle();
  const int idle = 10, interval = 5, count = 3;
  const unsigned int user_timeout_ms = 30000;

  ::setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
  ::setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof(interval));
  ::setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof(count));
  // also bounds how long unacknowledged data may stay in the send queue
  ::setsockopt(fd, IPPROTO_TCP, TCP_USER_TIMEOUT, &user_timeout_ms, sizeof(user_timeout_ms));
#endif
}

static detail::TlsConfig tls_config(const TCPOptions & options)
{
  detail::TlsConfig cfg;
  cfg.cert = options.tls_cert;
  cfg.key = options.tls_key;
  cfg.ca = options.tls_ca;
  cfg.verify = options.tls_verify;
  cfg.verify_client = options.tls_verify_client;
  return cfg;
}

/**
 * Run fn where it is safe to touch the sockets: on the io thread if there is
 * one running, right here otherwise.
 *
 * With an owned thread the call returns after fn has run, because the caller
 * is about to stop that thread. With a shared io_context fn is only queued.
 */
template<typename Fn>
static void run_on_io(IoContextRunner & runner, io_context & io, Fn fn)
{
  if (io.get_executor().running_in_this_thread()) {
    fn();
    return;
  }

  if (!runner.owns_thread()) {
    asio::post(io, std::move(fn));
    return;
  }

  if (!runner.is_running()) {
    fn();
    return;
  }

  struct Shared
  {
    std::atomic<bool> claimed {false};
    std::promise<void> done;
  };
  auto shared = std::make_shared<Shared>();
  auto future = shared->done.get_future();

  asio::post(
    io, [fn, shared]() {
      if (!shared->claimed.exchange(true)) {
        fn();
        shared->done.set_value();
      }
    });

  if (future.wait_for(std::chrono::seconds(1)) != std::future_status::ready) {
    // the io thread is busy or gone, do not wait for it forever
    if (!shared->claimed.exchange(true)) {
      fn();
    } else {
      future.wait();
    }
  }
}

namespace detail
{

class PlainStream : public Stream
{
public:
  explicit PlainStream(io_context & io)
  : sock(io)
  {}

  tcp::socket & socket() override
  {
    return sock;
  }

  void async_handshake(bool, const std::string &, IoCallback cb) override
  {
    auto self = shared_from_this();
    asio::post(sock.get_executor(), [self, cb]() {cb(error_code(), 0);});
  }

  void async_read_some(asio::mutable_buffer buf, IoCallback cb) override
  {
    auto self = shared_from_this();
    sock.async_read_some(buf, [self, cb](error_code ec, size_t bytes) {cb(ec, bytes);});
  }

  void async_write(std::array<asio::const_buffer, 2> bufs, IoCallback cb) override
  {
    // asio::async_write loops over partial writes internally and calls the
    // handler once everything is sent.
    auto self = shared_from_this();
    asio::async_write(sock, bufs, [self, cb](error_code ec, size_t bytes) {cb(ec, bytes);});
  }

private:
  tcp::socket sock;
};

std::shared_ptr<Stream> make_plain_stream(io_context & io)
{
  return std::make_shared<PlainStream>(io);
}

}  // namespace detail

static std::shared_ptr<detail::Stream> make_stream(
  io_context & io, const std::shared_ptr<detail::TlsContext> & tls_context)
{
  if (tls_context) {
    return detail::make_tls_stream(io, tls_context);
  }
  return detail::make_plain_stream(io);
}

/* -*- TCP client variant -*- */

//! Feeds decoded WebSocket frames back into the client.
struct MAVConnTCPClient::WsSink : public ws::Events
{
  explicit WsSink(MAVConnTCPClient & self_)
  : self(self_)
  {}

  void on_ws_data(const uint8_t * data, size_t len) override
  {
    if (self.closed) {
      return;
    }
    self.parse_buffer(PFX, const_cast<uint8_t *>(data), len, len);
  }

  void on_ws_ping(const uint8_t * data, size_t len) override
  {
    self.send_control(make_frame(ws::Opcode::pong, data, len));
  }

  void on_ws_close() override
  {
    self.ws_close_after_flush = true;
    self.send_control(make_frame(ws::Opcode::close, nullptr, 0));
  }

  std::vector<uint8_t> make_frame(ws::Opcode opcode, const uint8_t * data, size_t len)
  {
    // frames of a client are masked, those of a server are not
    uint8_t mask[4];
    const bool masked = !self.accepted;
    if (masked) {
      ws::make_mask(mask);
    }

    std::vector<uint8_t> frame(ws::MAX_HEADER_SIZE + len);
    const size_t hdr = ws::encode_header(frame.data(), opcode, len, masked ? mask : nullptr);
    if (len > 0) {
      std::memcpy(&frame[hdr], data, len);
      if (masked) {
        ws::apply_mask(&frame[hdr], len, mask);
      }
    }
    frame.resize(hdr + len);
    return frame;
  }

  MAVConnTCPClient & self;
};

MAVConnTCPClient::MAVConnTCPClient(
  uint8_t system_id, uint8_t component_id,
  std::string server_host_, uint16_t server_port_, asio::io_context * shared_io,
  const TCPOptions & options_)
: MAVConnInterface(system_id, component_id),
  io_runner(shared_io),
  io_context(io_runner.io()),
  accepted(false),
  options(options_),
  server_host(server_host_),
  server_port(server_port_),
  remote_name(host_port(server_host_, server_port_)),
  resolver(io_context),
  timer(io_context),
  is_destroying(false),
  closed(false),
  connected(false),
  generation(0),
  reconnect_delay(RECONNECT_DELAY_MIN),
  tx_in_progress(false),
  tx_is_control(false),
  tx_q{},
  tx_buf{},
  tx_header{},
  rx_buf{},
  ws_close_after_flush(false)
{
  if (options.tls) {
    tls_context = detail::make_tls_context(false, tls_config(options));
  }

  CONSOLE_BRIDGE_logInform(PFXd "Server address: %s", conn_id, remote_name.c_str());
}

MAVConnTCPClient::MAVConnTCPClient(
  uint8_t system_id, uint8_t component_id,
  asio::io_context & server_io,
  std::shared_ptr<detail::Stream> accepted_stream,
  const TCPOptions & options_)
: MAVConnInterface(system_id, component_id),
  io_runner(&server_io),
  io_context(io_runner.io()),
  accepted(true),
  options(options_),
  server_host(),
  server_port(0),
  resolver(io_context),
  timer(io_context),
  is_destroying(false),
  closed(false),
  connected(false),
  stream(std::move(accepted_stream)),
  generation(0),
  reconnect_delay(RECONNECT_DELAY_MIN),
  tx_in_progress(false),
  tx_is_control(false),
  tx_q{},
  tx_buf{},
  tx_header{},
  rx_buf{},
  ws_close_after_flush(false)
{
  error_code ec;
  const auto ep = stream->socket().remote_endpoint(ec);
  remote_name = ec ? std::string("unknown") : to_string_ss(ep);
}

MAVConnTCPClient::~MAVConnTCPClient()
{
  is_destroying = true;
  close();

  // If the client is already disconnected on error (By the io_context thread)
  // and io_context running
  if (io_runner.owns_thread() && io_runner.is_running()) {
    stop();
  }
}

template<void (MAVConnTCPClient::* Method)(asio::error_code, size_t)>
IoCallback MAVConnTCPClient::make_cb()
{
  return IoCallback{
    shared_from_this(),
    [](void * owner, uint32_t token, error_code ec, size_t bytes) {
      auto * self = static_cast<MAVConnTCPClient *>(owner);
      // a completion of a connection that was given up
      if (self->closed || token != self->generation) {
        return;
      }
      (self->*Method)(ec, bytes);
    },
    generation};
}

void MAVConnTCPClient::connect(
  const ReceivedCb & cb_handle_message,
  const ClosedCb & cb_handle_closed_port)
{
  message_received_cb = cb_handle_message;
  port_closed_cb = cb_handle_closed_port;

  // give some work to io_context before start
  auto sthis = shared_from_this();
  asio::post(io_context, [sthis]() {sthis->start_connect();});

  if (io_runner.owns_thread()) {
    // run io_context for async io
    io_runner.start(
      [this]() {
        utils::set_this_thread_name("mtcp%zu", conn_id);
        try {
          io_context.run();
        } catch (std::exception & ex) {
          CONSOLE_BRIDGE_logError(PFXd "io_context exception: %s", conn_id, ex.what());
        }
      });
  }
}

void MAVConnTCPClient::stop()
{
  if (!io_runner.owns_thread()) {
    return;
  }

  io_runner.shutdown_owned();
}

void MAVConnTCPClient::teardown()
{
  std::lock_guard<std::mutex> lock(mutex);

  generation++;
  connected = false;

  timer.cancel();
  resolver.cancel();
  if (stream) {
    stream->close();
    stream.reset();
  }

  tx_q.clear();
  tx_control_q.clear();
  tx_in_progress = false;
}

void MAVConnTCPClient::close_from_server()
{
  if (closed.exchange(true)) {
    return;
  }

  teardown();
}

void MAVConnTCPClient::close()
{
  if (closed.exchange(true)) {
    return;
  }

  if (is_destroying) {
    // nothing can be pending: every operation holds a reference to us
    teardown();
  } else {
    auto sthis = shared_from_this();
    run_on_io(io_runner, io_context, [sthis]() {sthis->teardown();});
  }

  // For owned contexts this is safe from callbacks: shutdown avoids self-join.
  if (io_runner.owns_thread()) {
    stop();
  }

  if (port_closed_cb) {
    port_closed_cb();
  }
}

void MAVConnTCPClient::fail(const std::string & reason)
{
  // runs on the io thread only
  bool was_connected;
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (closed) {
      return;
    }

    // whatever is still pending on that connection is of no interest
    generation++;
    was_connected = connected.exchange(false);

    timer.cancel();
    resolver.cancel();
    if (stream) {
      stream->close();
      stream.reset();
    }

    tx_q.clear();
    tx_control_q.clear();
    tx_in_progress = false;
  }

  if (accepted) {
    CONSOLE_BRIDGE_logInform(
      PFXd "client %s: %s", conn_id, remote_name.c_str(), reason.c_str());

    closed = true;
    if (was_connected) {
      emit_peer_event(PEER_ANY, PeerEvent::closed);
    }
    if (port_closed_cb) {
      port_closed_cb();
    }
    return;
  }

  // The delay starts over only after a connection that lasted: a server that
  // accepts and hangs up at once is not asked again every second.
  if (was_connected && std::chrono::steady_clock::now() - connected_at >= RECONNECT_STABLE_TIME) {
    reconnect_delay = RECONNECT_DELAY_MIN;
  }
  const auto delay = reconnect_delay;
  reconnect_delay = std::min(reconnect_delay * 2, RECONNECT_DELAY_MAX);

  if (was_connected) {
    CONSOLE_BRIDGE_logError(
      PFXd "connection to %s lost: %s, reconnecting in %.0f s", conn_id,
      remote_name.c_str(), reason.c_str(), delay.count() / 1000.0);
    emit_peer_event(PEER_ANY, PeerEvent::closed);
  } else {
    CONSOLE_BRIDGE_logWarn(
      PFXd "connection to %s failed: %s, next attempt in %.0f s", conn_id,
      remote_name.c_str(), reason.c_str(), delay.count() / 1000.0);
  }

  std::lock_guard<std::mutex> lock(mutex);
  if (closed) {
    return;
  }

  auto sthis = shared_from_this();
  timer.expires_after(delay);
  timer.async_wait(
    [sthis](error_code ec) {
      if (ec || sthis->closed) {
        return;
      }
      sthis->start_connect();
    });
}

void MAVConnTCPClient::start_connect()
{
  std::lock_guard<std::mutex> lock(mutex);
  if (closed) {
    return;
  }

  const uint32_t gen = ++generation;
  auto sthis = shared_from_this();

  stream = make_stream(io_context, tls_context);
  ws_close_after_flush = false;

  // one deadline for resolve, connect and the handshakes
  timer.expires_after(HANDSHAKE_TIMEOUT);
  timer.async_wait(
    [sthis, gen](error_code ec) {
      if (ec || sthis->closed || gen != sthis->generation || sthis->connected) {
        return;
      }
      sthis->fail("timeout");
    });

  resolver.async_resolve(
    server_host, std::to_string(server_port),
    [sthis, gen](error_code ec, tcp::resolver::results_type results) {
      if (sthis->closed || gen != sthis->generation) {
        return;
      }
      if (ec) {
        sthis->fail("resolve: " + ec.message());
        return;
      }

      std::lock_guard<std::mutex> lock(sthis->mutex);
      if (sthis->closed || !sthis->stream) {
        return;
      }

      asio::async_connect(
        sthis->stream->socket(), results,
        [sthis, gen](error_code ec, const tcp::endpoint &) {
          if (sthis->closed || gen != sthis->generation) {
            return;
          }
          if (ec) {
            sthis->fail("connect: " + ec.message());
            return;
          }
          sthis->start_handshake();
        });
    });
}

void MAVConnTCPClient::start_accepted()
{
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (closed) {
      return;
    }

    const uint32_t gen = generation;
    auto sthis = shared_from_this();

    // a client that connects and stays silent must not keep a slot forever
    timer.expires_after(HANDSHAKE_TIMEOUT);
    timer.async_wait(
      [sthis, gen](error_code ec) {
        if (ec || sthis->closed || gen != sthis->generation || sthis->connected) {
          return;
        }
        sthis->fail("handshake timeout");
      });
  }

  start_handshake();
}

void MAVConnTCPClient::start_handshake()
{
  std::lock_guard<std::mutex> lock(mutex);
  if (closed || !stream) {
    return;
  }

  tune_socket(stream->socket());
  // the name the certificate is checked against, and sent as SNI
  const auto & tls_name = options.tls_server_name.empty() ? server_host : options.tls_server_name;
  stream->async_handshake(accepted, tls_name, make_cb<&MAVConnTCPClient::on_tls_handshake>());
}

void MAVConnTCPClient::on_tls_handshake(error_code ec, size_t)
{
  if (ec) {
    fail("handshake: " + ec.message());
    return;
  }

  if (!options.websocket) {
    on_ready();
    return;
  }

  ws_handshake.clear();
  ws_decoder = std::make_unique<ws::Decoder>(accepted);

  if (!accepted) {
    ws_key = ws::make_key();
    const auto request = ws::make_client_request(remote_name, options.path, ws_key);
    send_control(std::vector<uint8_t>(request.begin(), request.end()));
  }

  std::lock_guard<std::mutex> lock(mutex);
  if (closed || !stream) {
    return;
  }
  stream->async_read_some(buffer(rx_buf), make_cb<&MAVConnTCPClient::on_ws_handshake_read>());
}

void MAVConnTCPClient::on_ws_handshake_read(error_code ec, size_t bytes)
{
  if (ec) {
    fail("websocket handshake: " + ec.message());
    return;
  }

  ws_handshake.append(reinterpret_cast<const char *>(rx_buf.data()), bytes);

  const auto end = ws_handshake.find("\r\n\r\n");
  if (end == std::string::npos) {
    if (ws_handshake.size() > ws::MAX_HANDSHAKE_SIZE) {
      fail("websocket handshake: too large");
      return;
    }

    std::lock_guard<std::mutex> lock(mutex);
    if (closed || !stream) {
      return;
    }
    stream->async_read_some(
      buffer(rx_buf), make_cb<&MAVConnTCPClient::on_ws_handshake_read>());
    return;
  }

  const std::string head = ws_handshake.substr(0, end + 4);
  // the other side may have sent frames right behind the head
  std::vector<uint8_t> rest(ws_handshake.begin() + end + 4, ws_handshake.end());
  ws_handshake.clear();

  std::string err;
  if (accepted) {
    std::string key;
    bool subprotocol = false;

    if (!ws::parse_client_request(head, key, subprotocol, err)) {
      CONSOLE_BRIDGE_logWarn(
        PFXd "client %s: websocket handshake: %s", conn_id, remote_name.c_str(), err.c_str());

      // tell the client, then hang up
      const auto reject = ws::make_server_reject();
      ws_close_after_flush = true;
      send_control(std::vector<uint8_t>(reject.begin(), reject.end()));
      return;
    }

    const auto response = ws::make_server_response(key, subprotocol);
    send_control(std::vector<uint8_t>(response.begin(), response.end()));
  } else {
    if (!ws::check_server_response(head, ws_key, err)) {
      fail("websocket handshake: " + err);
      return;
    }
  }

  const uint32_t gen = generation;
  on_ready();

  if (!rest.empty() && !closed && gen == generation) {
    process_rx(rest.data(), rest.size());
  }
}

void MAVConnTCPClient::on_ready()
{
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (closed) {
      return;
    }

    timer.cancel();
    connected = true;
    connected_at = std::chrono::steady_clock::now();
    tx_overflow = false;
  }

  // a frame cut by the previous connection must not swallow the next one
  reset_rx_parser();

  if (accepted) {
    CONSOLE_BRIDGE_logInform(PFXd "Got client, address: %s", conn_id, remote_name.c_str());
  } else {
    CONSOLE_BRIDGE_logInform(PFXd "Connected to %s", conn_id, remote_name.c_str());
  }

  emit_peer_event(PEER_ANY, PeerEvent::opened);
  do_recv();
}

void MAVConnTCPClient::do_recv()
{
  std::lock_guard<std::mutex> lock(mutex);
  if (closed || !stream) {
    return;
  }

  stream->async_read_some(buffer(rx_buf), make_cb<&MAVConnTCPClient::on_read>());
}

void MAVConnTCPClient::on_read(error_code ec, size_t bytes)
{
  if (ec) {
    fail("receive: " + ec.message());
    return;
  }

  const uint32_t gen = generation;
  process_rx(rx_buf.data(), bytes);

  // the message handler may have closed the link
  if (!closed && gen == generation) {
    do_recv();
  }
}

void MAVConnTCPClient::process_rx(uint8_t * data, size_t bytes)
{
  if (!options.websocket) {
    parse_buffer(PFX, data, bytes, bytes);
    return;
  }

  WsSink sink(*this);
  std::string err;
  if (!ws_decoder->feed(data, bytes, sink, err)) {
    fail("websocket: " + err);
  }
}

void MAVConnTCPClient::send_control(std::vector<uint8_t> && data)
{
  bool overflow = false;
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (closed || !stream) {
      return;
    }

    // Answers to the peer's control frames. One that asks faster than it
    // reads the answers (a flood of pings) is cut off, not buffered.
    if (tx_control_q.size() >= MAX_CONTROL_QUEUE) {
      overflow = true;
    } else {
      tx_control_q.push_back(std::move(data));
      if (tx_in_progress) {
        return;
      }
      tx_in_progress = true;
    }
  }

  if (overflow) {
    fail("too many control frames waiting, peer does not read");
    return;
  }

  do_send();
}

void MAVConnTCPClient::do_send()
{
  std::lock_guard<std::mutex> lock(mutex);
  if (closed || !stream) {
    tx_in_progress = false;
    return;
  }

  std::array<asio::const_buffer, 2> bufs;

  if (!tx_control_q.empty()) {
    tx_is_control = true;
    bufs = {buffer(tx_control_q.front()), asio::const_buffer()};
  } else if (!tx_q.empty() && connected) {
    tx_is_control = false;
    // out of the queue, which may drop its head while this one is written
    tx_buf = tx_q.front();
    tx_q.pop_front();
    auto & buf_ref = tx_buf;

    if (options.websocket) {
      // one binary frame per queued buffer; client frames are masked
      uint8_t mask[4];
      if (!accepted) {
        ws::make_mask(mask);
      }

      const size_t hdr = ws::encode_header(
        tx_header.data(), ws::Opcode::binary, buf_ref.nbytes(), accepted ? nullptr : mask);
      if (!accepted) {
        ws::apply_mask(buf_ref.dpos(), buf_ref.nbytes(), mask);
      }

      bufs = {buffer(tx_header.data(), hdr), buffer(buf_ref.dpos(), buf_ref.nbytes())};
    } else {
      bufs = {buffer(buf_ref.dpos(), buf_ref.nbytes()), asio::const_buffer()};
    }
  } else {
    tx_in_progress = false;
    return;
  }

  tx_in_progress = true;
  stream->async_write(bufs, make_cb<&MAVConnTCPClient::on_written>());
}

void MAVConnTCPClient::on_written(error_code ec, size_t bytes)
{
  if (ec) {
    fail("send: " + ec.message());
    return;
  }

  bool hang_up = false;
  {
    std::lock_guard<std::mutex> lock(mutex);

    if (tx_is_control) {
      if (!tx_control_q.empty()) {
        tx_control_q.pop_front();
      }
      hang_up = ws_close_after_flush && tx_control_q.empty();
    } else {
      iostat_tx_add(bytes);
    }
  }

  if (hang_up) {
    fail("websocket closed");
    return;
  }

  do_send();
}

template<typename ... Args>
void MAVConnTCPClient::enqueue(Args && ... args)
{
  if (!connected) {
    // not an error: the link is (re)connecting
    CONSOLE_BRIDGE_logDebug(PFXd "send: not connected, message dropped", conn_id);
    return;
  }

  bool start_chain = false;
  bool drop_client = false;
  {
    std::lock_guard<std::mutex> lock(mutex);
    prepare_signing_send();

#if defined(__unix__) || defined(__APPLE__)
    // Fast path: nothing is waiting and there is no TLS layer, so the message
    // is written to the socket right here, in the caller's thread, with one
    // system call. No queue node, no handler, no wakeup of the io thread.
    // What the socket does not take at once goes through the queue.
    if (!tx_in_progress && !options.tls && stream && tx_q.empty() && tx_control_q.empty()) {
      MsgBuffer buf(std::forward<Args>(args)...);
      std::array<uint8_t, 14> header;
      size_t header_len = 0;

      if (options.websocket) {
        // one binary frame per message; client frames are masked
        uint8_t mask[4];
        if (!accepted) {
          ws::make_mask(mask);
        }
        header_len = ws::encode_header(
          header.data(), ws::Opcode::binary, buf.nbytes(), accepted ? nullptr : mask);
        if (!accepted) {
          ws::apply_mask(buf.dpos(), buf.nbytes(), mask);
        }
      }

      iovec iov[2] = {
        {header.data(), header_len},
        {buf.dpos(), static_cast<size_t>(buf.nbytes())}};
      msghdr msg {};
      msg.msg_iov = iov;
      msg.msg_iovlen = 2;

      const size_t total = header_len + buf.nbytes();
      const ssize_t n = ::sendmsg(
        stream->socket().native_handle(), &msg, MSG_DONTWAIT | MSG_NOSIGNAL);
      iostat_tx_add(buf.nbytes());
      if (n == static_cast<ssize_t>(total)) {
        return;
      }

      // The socket buffer is full, or there is an error, which the write of
      // the rest will meet again and report. The rest is sent as it is,
      // before anything else.
      const size_t done = n > 0 ? static_cast<size_t>(n) : 0;
      std::vector<uint8_t> rest;
      rest.reserve(total - done);
      if (done < header_len) {
        rest.insert(rest.end(), header.begin() + done, header.begin() + header_len);
      }
      const size_t skip = done > header_len ? done - header_len : 0;
      rest.insert(rest.end(), buf.dpos() + skip, buf.dpos() + buf.nbytes());

      tx_control_q.push_back(std::move(rest));
      tx_in_progress = true;
      start_chain = true;
    } else   // NOLINT(readability/braces)
#endif
    if (accepted && tx_q.size() >= MAX_TXQ_SIZE) {
      // A client of the server that does not read. It is disconnected, not
      // kept with a queue of its own to fill for ever.
      if (tx_overflow.exchange(true)) {
        return;
      }
      drop_client = true;
    } else {
      // The link to the server does not keep up. What has waited longest is
      // worth the least: the new message takes its place. The one being
      // written is not in tx_q.
      if (tx_q.size() >= MAX_TXQ_SIZE) {
        tx_q.pop_front();
        iostat_tx_dropped(PFX);
      }

      tx_q.emplace_back(std::forward<Args>(args)...);
      // Only the producer that turns the queue from idle to active posts a send
      // handler; an in-progress chain drains everything enqueued meanwhile.
      if (!tx_in_progress) {
        tx_in_progress = true;
        start_chain = true;
      }
    }
  }
  if (drop_client) {
    CONSOLE_BRIDGE_logWarn(
      PFXd "client %s does not read, %zu messages waiting: disconnecting", conn_id,
      remote_name.c_str(), static_cast<size_t>(MAX_TXQ_SIZE));
    auto sthis = shared_from_this();
    asio::post(
      io_context, [sthis]() {
        sthis->fail("send queue overflow");
      });
    return;
  }
  if (start_chain) {
    auto sthis = shared_from_this();
    asio::post(io_context, [sthis]() {sthis->do_send();});
  }
}

void MAVConnTCPClient::send_bytes(const uint8_t * bytes, size_t length)
{
  if (!is_open()) {
    CONSOLE_BRIDGE_logError(PFXd "send: channel closed!", conn_id);
    return;
  }

  enqueue(bytes, length);
}

void MAVConnTCPClient::send_message(const mavlink_message_t * message)
{
  assert(message != nullptr);

  if (!is_open()) {
    CONSOLE_BRIDGE_logError(PFXd "send: channel closed!", conn_id);
    return;
  }

  log_send(PFX, message);

  enqueue(message, get_status_p());
}

void MAVConnTCPClient::send_message(const mavlink::Message & message, const uint8_t source_compid)
{
  if (!is_open()) {
    CONSOLE_BRIDGE_logError(PFXd "send: channel closed!", conn_id);
    return;
  }

  log_send_obj(PFX, message);

  enqueue(message, get_status_p(), sys_id, source_compid);
}

std::vector<PeerInfo> MAVConnTCPClient::get_peers()
{
  if (!connected) {
    return {};
  }

  return {PeerInfo{PEER_ANY, remote_name, true}};
}

/* -*- TCP server variant -*- */

MAVConnTCPServer::MAVConnTCPServer(
  uint8_t system_id, uint8_t component_id,
  std::string server_host, uint16_t server_port, asio::io_context * shared_io,
  const TCPOptions & options_)
: MAVConnInterface(system_id, component_id),
  io_runner(shared_io),
  io_context(io_runner.io()),
  acceptor(io_context),
  accept_timer(io_context),
  options(options_),
  is_destroying(false),
  closed(false),
  last_peer_id(PEER_ANY)
{
  if (!resolve_address_tcp(io_context, conn_id, server_host, server_port, bind_ep)) {
    throw DeviceError("tcp-l: resolve", "Bind address resolve failed");
  }

  if (options.tls) {
    tls_context = detail::make_tls_context(true, tls_config(options));
  }

  CONSOLE_BRIDGE_logInform(PFXd "Bind address: %s", conn_id, to_string_ss(bind_ep).c_str());

  try {
    acceptor.open(bind_ep.protocol());
    acceptor.set_option(tcp::acceptor::reuse_address(true));
    acceptor.bind(bind_ep);
#if defined(__linux__) && defined(TCP_FASTOPEN)
    // Lets a client that uses TCP Fast Open send its first bytes (the TLS or
    // WebSocket hello) with the SYN. Best effort, off unless the system allows it.
    const int tfo_queue = 16;
    ::setsockopt(
      acceptor.native_handle(), IPPROTO_TCP, TCP_FASTOPEN, &tfo_queue, sizeof(tfo_queue));
#endif
    acceptor.listen();
  } catch (asio::system_error & err) {
    throw DeviceError("tcp-l", err);
  }
}

MAVConnTCPServer::~MAVConnTCPServer()
{
  is_destroying = true;
  close();
}

void MAVConnTCPServer::connect(
  const ReceivedCb & cb_handle_message,
  const ClosedCb & cb_handle_closed_port)
{
  message_received_cb = cb_handle_message;
  port_closed_cb = cb_handle_closed_port;

  // give some work to io_context before start
  auto sthis = shared_from_this();
  asio::post(io_context, [sthis]() {sthis->do_accept();});

  if (io_runner.owns_thread()) {
    // run io_context for async io
    io_runner.start(
      [this]() {
        utils::set_this_thread_name("mtcps%zu", conn_id);
        try {
          io_context.run();
        } catch (std::exception & ex) {
          CONSOLE_BRIDGE_logError(PFXd "io_context exception: %s", conn_id, ex.what());
        }
      });
  }
}

void MAVConnTCPServer::teardown()
{
  std::list<Client> clients;
  {
    std::lock_guard<std::mutex> lock(mutex);

    error_code ec;
    acceptor.close(ec);
    accept_timer.cancel();
    clients.swap(client_list);
  }

  for (auto & client : clients) {
    client.link->close_from_server();
  }
}

void MAVConnTCPServer::close()
{
  if (closed.exchange(true)) {
    return;
  }

  CONSOLE_BRIDGE_logInform(
    PFXd "Terminating server. "
    "All connections will be closed.",
    conn_id);

  if (is_destroying) {
    teardown();
  } else {
    auto sthis = shared_from_this();
    run_on_io(io_runner, io_context, [sthis]() {sthis->teardown();});
  }

  if (io_runner.owns_thread()) {
    io_runner.shutdown_owned();
  }

  if (port_closed_cb) {
    port_closed_cb();
  }
}

MAVConnTCPServer::ClientList MAVConnTCPServer::get_clients()
{
  std::lock_guard<std::mutex> lock(mutex);
  ClientList clients;

  for (const auto & client : client_list) {
    clients.push_back(client.link);
  }

  return clients;
}

std::vector<PeerInfo> MAVConnTCPServer::get_peers()
{
  std::lock_guard<std::mutex> lock(mutex);
  std::vector<PeerInfo> peers;

  for (const auto & client : client_list) {
    if (client.opened) {
      peers.push_back(PeerInfo{client.id, client.link->remote_name, true});
    }
  }

  return peers;
}

PeerId MAVConnTCPServer::next_peer_id_locked()
{
  for (;; ) {
    if (++last_peer_id == PEER_ANY) {
      continue;
    }

    const auto id = last_peer_id;
    const bool used = std::any_of(
      client_list.begin(), client_list.end(),
      [id](const Client & client) {return client.id == id;});
    if (!used) {
      return id;
    }
  }
}

mavlink_status_t MAVConnTCPServer::get_status()
{
  mavlink_status_t status {};
  for (auto & instp : get_clients()) {
    auto inst_status = instp->get_status();

    // [[[cog:
    // for f in ('packet_rx_success_count', 'packet_rx_drop_count',
    //     'buffer_overrun', 'parse_error'):
    //     cog.outl("status.{f} += inst_status.{f};".format(**locals()))
    // ]]]
    status.packet_rx_success_count += inst_status.packet_rx_success_count;
    status.packet_rx_drop_count += inst_status.packet_rx_drop_count;
    status.buffer_overrun += inst_status.buffer_overrun;
    status.parse_error += inst_status.parse_error;
    // [[[end]]] (sum: zVguRtOlY8)

    /* seq counters always 0 for this connection type */
  }

  return status;
}

MAVConnInterface::IOStat MAVConnTCPServer::get_iostat()
{
  MAVConnInterface::IOStat iostat {};
  for (auto & instp : get_clients()) {
    auto inst_iostat = instp->get_iostat();

    // [[[cog:
    // for p in ('tx', 'rx'):
    //     for f in ('total_bytes', 'speed'):
    //         cog.outl("iostat.{p}_{f} += inst_iostat.{p}_{f};".format(**locals()))
    // ]]]
    iostat.tx_total_bytes += inst_iostat.tx_total_bytes;
    iostat.tx_speed += inst_iostat.tx_speed;
    iostat.rx_total_bytes += inst_iostat.rx_total_bytes;
    iostat.rx_speed += inst_iostat.rx_speed;
    // [[[end]]] (sum: uGx8hu4rFe)
  }

  return iostat;
}

void MAVConnTCPServer::send_bytes(const uint8_t * bytes, size_t length)
{
  for (auto & instp : get_clients()) {
    instp->send_bytes(bytes, length);
  }
}

void MAVConnTCPServer::send_message(const mavlink_message_t * message)
{
  for (auto & instp : get_clients()) {
    instp->send_message(message);
  }
}

void MAVConnTCPServer::send_message(const mavlink::Message & message, const uint8_t source_compid)
{
  for (auto & instp : get_clients()) {
    instp->send_message(message, source_compid);
  }
}

void MAVConnTCPServer::send_message_to(PeerId peer, const mavlink_message_t * message)
{
  if (peer == PEER_ANY) {
    send_message(message);
    return;
  }

  std::shared_ptr<MAVConnTCPClient> instp;
  {
    std::lock_guard<std::mutex> lock(mutex);
    for (const auto & client : client_list) {
      if (client.id == peer) {
        instp = client.link;
        break;
      }
    }
  }

  // a message for a client that is gone is dropped
  if (instp) {
    instp->send_message(message);
  }
}

void MAVConnTCPServer::do_accept()
{
  std::lock_guard<std::mutex> lock(mutex);
  if (closed) {
    return;
  }

  auto sthis = shared_from_this();
  auto stream = make_stream(io_context, tls_context);
  acceptor.async_accept(
    stream->socket(),
    [sthis, stream](error_code error) {
      if (sthis->closed || error == asio::error::operation_aborted) {
        return;
      }

      if (error) {
        // Out of descriptors and the like: the listener itself is fine, do
        // not tear the server down, try again a bit later.
        CONSOLE_BRIDGE_logError(PFXd "accept: %s", sthis->conn_id, error.message().c_str());

        std::lock_guard<std::mutex> lock(sthis->mutex);
        if (sthis->closed) {
          return;
        }
        sthis->accept_timer.expires_after(std::chrono::seconds(1));
        sthis->accept_timer.async_wait(
          [sthis](error_code ec) {
            if (!ec) {
              sthis->do_accept();
            }
          });
        return;
      }

      std::shared_ptr<MAVConnTCPClient> client;
      PeerId id = PEER_ANY;
      {
        std::lock_guard<std::mutex> lock(sthis->mutex);

        if (sthis->client_list.size() >= sthis->options.max_peers) {
          CONSOLE_BRIDGE_logWarn(
            PFXd "Too many clients (%zu), connection refused",
            sthis->conn_id, sthis->client_list.size());
          stream->close();
        } else {
          id = sthis->next_peer_id_locked();
          client = std::make_shared<MAVConnTCPClient>(
            sthis->sys_id, sthis->comp_id, sthis->io_context, stream, sthis->options);
          // Each accepted client has its own parser, timestamp and replay state.
          if (sthis->signing_enabled) {
            sthis->copy_signing_to(*client);
          }
          sthis->client_list.push_back(Client{id, client, false});
        }
      }

      if (client) {
        // The client must not keep the server alive: the server owns it.
        std::weak_ptr<MAVConnTCPServer> weak_server{sthis};

        client->message_received_cb =
        [weak_server, id](const mavlink_message_t * msg, const Framing framing) {
          if (auto server = weak_server.lock()) {
            server->emit_message(id, msg, framing);
          }
        };
        client->peer_event_cb = [weak_server, id](PeerId, PeerEvent event) {
          if (event != PeerEvent::opened) {
            return;     // the end is reported by port_closed_cb
          }
          if (auto server = weak_server.lock()) {
            server->client_opened(id);
          }
        };
        client->port_closed_cb = [weak_server, id]() {
          if (auto server = weak_server.lock()) {
            server->client_closed(id);
          }
        };

        client->start_accepted();
      }

      sthis->do_accept();
    });
}

void MAVConnTCPServer::client_opened(PeerId id)
{
  {
    std::lock_guard<std::mutex> lock(mutex);

    auto it = std::find_if(
      client_list.begin(), client_list.end(),
      [id](const Client & client) {return client.id == id;});
    if (it == client_list.end()) {
      return;
    }
    it->opened = true;
  }

  emit_peer_event(id, PeerEvent::opened);
}

void MAVConnTCPServer::client_closed(PeerId id)
{
  Client gone;
  {
    std::lock_guard<std::mutex> lock(mutex);

    auto it = std::find_if(
      client_list.begin(), client_list.end(),
      [id](const Client & client) {return client.id == id;});
    if (it == client_list.end()) {
      return;
    }

    gone = *it;
    client_list.erase(it);
  }

  CONSOLE_BRIDGE_logInform(
    PFXd "Client connection closed, address: %s",
    conn_id, gone.link->remote_name.c_str());

  if (gone.opened) {
    emit_peer_event(id, PeerEvent::closed);
  }
}
}       // namespace mavconn
