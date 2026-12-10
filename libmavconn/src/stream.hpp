//
// libmavconn
// Copyright 2026 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//
/**
 * @brief Byte stream under a TCP link: plain socket or TLS
 * @file stream.hpp
 *
 * @addtogroup mavconn
 * @{
 */

#pragma once
#ifndef STREAM_HPP_
#define STREAM_HPP_

#include <array>
#include <memory>
#include <string>

#include <asio.hpp>

namespace mavconn
{
namespace detail
{

/**
 * Completion handler without a heap allocation of its own: the owner is kept
 * alive by the shared pointer, the token tells which connection attempt the
 * operation belongs to.
 */
struct IoCallback
{
  using Fn = void (*)(void * owner, uint32_t token, asio::error_code ec, size_t bytes);

  std::shared_ptr<void> owner;
  Fn fn;
  uint32_t token;

  void operator()(asio::error_code ec, size_t bytes = 0) const
  {
    fn(owner.get(), token, ec, bytes);
  }
};

//! TLS parameters, file paths as given in the URL.
struct TlsConfig
{
  std::string cert;       //!< certificate chain, PEM
  std::string key;        //!< private key, PEM
  std::string ca;         //!< CA bundle to verify the other side with, PEM
  bool verify {true};     //!< client: verify the server certificate
  bool verify_client {false};  //!< server: require a client certificate signed by ca
};

class TlsContext;

class Stream : public std::enable_shared_from_this<Stream>
{
public:
  virtual ~Stream() = default;

  virtual asio::ip::tcp::socket & socket() = 0;

  /**
   * Whatever has to happen after the TCP connection is up and before data.
   * @param[in] host  client only: name the server certificate must match
   */
  virtual void async_handshake(bool server, const std::string & host, IoCallback cb) = 0;
  virtual void async_read_some(asio::mutable_buffer buf, IoCallback cb) = 0;
  //! Write both buffers completely, in order.
  virtual void async_write(std::array<asio::const_buffer, 2> bufs, IoCallback cb) = 0;

  //! Close the socket. Pending operations complete with an error.
  void close()
  {
    asio::error_code ec;
    socket().shutdown(asio::ip::tcp::socket::shutdown_both, ec);
    socket().close(ec);
  }
};

std::shared_ptr<Stream> make_plain_stream(asio::io_context & io);

//! Is TLS support compiled in?
bool tls_supported();

/**
 * Load certificates and keys.
 * @throws DeviceError if TLS is not compiled in, or the files cannot be used
 */
std::shared_ptr<TlsContext> make_tls_context(bool server, const TlsConfig & config);
std::shared_ptr<Stream> make_tls_stream(
  asio::io_context & io, std::shared_ptr<TlsContext> context);

}  // namespace detail
}  // namespace mavconn

#endif  // STREAM_HPP_
