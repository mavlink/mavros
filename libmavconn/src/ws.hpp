//
// libmavconn
// Copyright 2026 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//
/**
 * @brief Minimal WebSocket (RFC 6455) codec for MAVLink over ws:// and wss://
 * @file ws.hpp
 *
 * Only what a MAVLink byte stream needs: the opening handshake, binary data
 * frames (fragmented or not), ping/pong and close. No extensions.
 *
 * @addtogroup mavconn
 * @{
 */

#pragma once
#ifndef WS_HPP_
#define WS_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace mavconn
{
namespace ws
{

//! Subprotocol offered by the client and confirmed by the server if offered.
static constexpr auto SUBPROTOCOL = "mavlink";
//! Largest HTTP request/response head we read.
static constexpr size_t MAX_HANDSHAKE_SIZE = 8192;
//! Largest data frame accepted. MAVLink frames are below 300 bytes.
static constexpr uint64_t MAX_FRAME_SIZE = 1024 * 1024;
//! Largest frame header: 2 + 8 (length) + 4 (mask).
static constexpr size_t MAX_HEADER_SIZE = 14;

enum class Opcode : uint8_t
{
  continuation = 0x0,
  text = 0x1,
  binary = 0x2,
  close = 0x8,
  ping = 0x9,
  pong = 0xA,
};

std::string base64_encode(const uint8_t * data, size_t len);
std::array<uint8_t, 20> sha1(const std::string & data);

//! Random Sec-WebSocket-Key.
std::string make_key();
//! Sec-WebSocket-Accept value for a key.
std::string accept_key(const std::string & key);

std::string make_client_request(
  const std::string & host, const std::string & path,
  const std::string & key);

/**
 * Check server's answer to make_client_request().
 * @param[in] head  response up to and including the empty line
 */
bool check_server_response(const std::string & head, const std::string & key, std::string & err);

/**
 * Parse client's upgrade request.
 * @param[in]  head          request up to and including the empty line
 * @param[out] key           Sec-WebSocket-Key
 * @param[out] subprotocol   true if the client offered SUBPROTOCOL
 */
bool parse_client_request(
  const std::string & head, std::string & key, bool & subprotocol,
  std::string & err);

std::string make_server_response(const std::string & key, bool subprotocol);
//! Answer to a request that is not a valid upgrade.
std::string make_server_reject();

/**
 * Write a frame header (FIN is always set).
 * @param[out] out   at least MAX_HEADER_SIZE bytes
 * @param[in]  mask  masking key, or nullptr for unmasked (server) frames
 * @return header length
 */
size_t encode_header(
  uint8_t * out, Opcode opcode, uint64_t payload_len,
  const uint8_t * mask);

//! Apply the masking key to a payload, in place.
void apply_mask(uint8_t * data, size_t len, const uint8_t * mask, size_t offset = 0);

//! Random masking key.
void make_mask(uint8_t * mask);

//! Receiver of decoded frames.
class Events
{
public:
  virtual ~Events() = default;
  //! Payload bytes of data frames, in stream order. May be called per chunk.
  virtual void on_ws_data(const uint8_t * data, size_t len) = 0;
  virtual void on_ws_ping(const uint8_t * data, size_t len) = 0;
  virtual void on_ws_close() = 0;
};

/**
 * Incremental frame decoder.
 */
class Decoder
{
public:
  //! @param[in] expect_masked  true on the server side: clients must mask
  explicit Decoder(bool expect_masked);

  /**
   * Feed received bytes. Payload is unmasked in place.
   * @return false on a protocol violation, the connection must be closed
   */
  bool feed(uint8_t * data, size_t len, Events & events, std::string & err);

private:
  enum class State : uint8_t
  {
    header,
    payload,
  };

  bool parse_header(std::string & err);

  bool expect_masked;
  State state;
  bool in_message;                 //!< a fragmented data message is open

  std::array<uint8_t, MAX_HEADER_SIZE> hdr;
  size_t hdr_len;

  Opcode opcode;
  bool fin;
  bool masked;
  std::array<uint8_t, 4> mask;
  uint64_t remaining;              //!< payload bytes of the frame still to come
  uint64_t offset;                 //!< payload bytes of the frame already seen

  std::array<uint8_t, 125> ctl;    //!< control frame payload
  size_t ctl_len;
};

}  // namespace ws
}  // namespace mavconn

#endif  // WS_HPP_
