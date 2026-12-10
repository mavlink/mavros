//
// libmavconn
// Copyright 2026 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//
/**
 * @brief Minimal WebSocket (RFC 6455) codec
 * @file ws.cpp
 *
 * @addtogroup mavconn
 * @{
 */

#include <algorithm>
#include <array>
#include <cctype>
#include <cstring>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "ws.hpp"

namespace mavconn
{
namespace ws
{

static constexpr auto GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";

std::string base64_encode(const uint8_t * data, size_t len)
{
  static constexpr char tbl[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

  std::string out;
  out.reserve((len + 2) / 3 * 4);

  for (size_t i = 0; i < len; i += 3) {
    const uint32_t b0 = data[i];
    const uint32_t b1 = (i + 1 < len) ? data[i + 1] : 0;
    const uint32_t b2 = (i + 2 < len) ? data[i + 2] : 0;
    const uint32_t v = (b0 << 16) | (b1 << 8) | b2;

    out.push_back(tbl[(v >> 18) & 0x3f]);
    out.push_back(tbl[(v >> 12) & 0x3f]);
    out.push_back((i + 1 < len) ? tbl[(v >> 6) & 0x3f] : '=');
    out.push_back((i + 2 < len) ? tbl[v & 0x3f] : '=');
  }

  return out;
}

static inline uint32_t rol(uint32_t v, unsigned bits)
{
  return (v << bits) | (v >> (32 - bits));
}

// SHA-1 is what the WebSocket handshake prescribes. It is not used for
// anything that needs a secure hash.
std::array<uint8_t, 20> sha1(const std::string & data)
{
  uint32_t h[5] = {0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0};

  std::vector<uint8_t> msg(data.begin(), data.end());
  const uint64_t bit_len = static_cast<uint64_t>(msg.size()) * 8;
  msg.push_back(0x80);
  while (msg.size() % 64 != 56) {
    msg.push_back(0);
  }
  for (int i = 7; i >= 0; i--) {
    msg.push_back(static_cast<uint8_t>(bit_len >> (i * 8)));
  }

  for (size_t chunk = 0; chunk < msg.size(); chunk += 64) {
    uint32_t w[80];
    for (size_t i = 0; i < 16; i++) {
      const uint8_t * p = &msg[chunk + i * 4];
      w[i] = (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) | (uint32_t(p[2]) << 8) | p[3];
    }
    for (size_t i = 16; i < 80; i++) {
      w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    }

    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
    for (size_t i = 0; i < 80; i++) {
      uint32_t f, k;
      if (i < 20) {
        f = (b & c) | (~b & d);
        k = 0x5A827999;
      } else if (i < 40) {
        f = b ^ c ^ d;
        k = 0x6ED9EBA1;
      } else if (i < 60) {
        f = (b & c) | (b & d) | (c & d);
        k = 0x8F1BBCDC;
      } else {
        f = b ^ c ^ d;
        k = 0xCA62C1D6;
      }

      const uint32_t tmp = rol(a, 5) + f + e + k + w[i];
      e = d;
      d = c;
      c = rol(b, 30);
      b = a;
      a = tmp;
    }

    h[0] += a;
    h[1] += b;
    h[2] += c;
    h[3] += d;
    h[4] += e;
  }

  std::array<uint8_t, 20> out;
  for (size_t i = 0; i < 5; i++) {
    out[i * 4 + 0] = static_cast<uint8_t>(h[i] >> 24);
    out[i * 4 + 1] = static_cast<uint8_t>(h[i] >> 16);
    out[i * 4 + 2] = static_cast<uint8_t>(h[i] >> 8);
    out[i * 4 + 3] = static_cast<uint8_t>(h[i]);
  }
  return out;
}

static std::mt19937 & rng()
{
  thread_local std::mt19937 gen{std::random_device{}()};
  return gen;
}

std::string make_key()
{
  std::array<uint8_t, 16> nonce;
  for (auto & b : nonce) {
    b = static_cast<uint8_t>(rng()());
  }
  return base64_encode(nonce.data(), nonce.size());
}

void make_mask(uint8_t * mask)
{
  const uint32_t v = rng()();
  std::memcpy(mask, &v, 4);
}

std::string accept_key(const std::string & key)
{
  const auto digest = sha1(key + GUID);
  return base64_encode(digest.data(), digest.size());
}

static std::string to_lower(std::string s)
{
  std::transform(
    s.begin(), s.end(), s.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return s;
}

static std::string trim(const std::string & s)
{
  const auto b = s.find_first_not_of(" \t");
  if (b == std::string::npos) {
    return {};
  }
  const auto e = s.find_last_not_of(" \t");
  return s.substr(b, e - b + 1);
}

//! Does a comma separated header value contain the token (case-insensitive)?
static bool has_token(const std::string & value, const std::string & token)
{
  size_t pos = 0;
  while (pos <= value.size()) {
    auto end = value.find(',', pos);
    if (end == std::string::npos) {
      end = value.size();
    }
    if (to_lower(trim(value.substr(pos, end - pos))) == token) {
      return true;
    }
    pos = end + 1;
  }
  return false;
}

struct HttpHead
{
  std::string start_line;
  // lower-cased name -> value; repeated headers are joined with a comma
  std::vector<std::pair<std::string, std::string>> headers;

  std::string get(const std::string & name) const
  {
    for (const auto & kv : headers) {
      if (kv.first == name) {
        return kv.second;
      }
    }
    return {};
  }
};

static bool parse_head(const std::string & head, HttpHead & out, std::string & err)
{
  size_t pos = 0;
  bool first = true;

  while (pos < head.size()) {
    auto eol = head.find("\r\n", pos);
    if (eol == std::string::npos) {
      err = "malformed HTTP head";
      return false;
    }

    const std::string line = head.substr(pos, eol - pos);
    pos = eol + 2;

    if (first) {
      out.start_line = line;
      first = false;
      continue;
    }
    if (line.empty()) {
      return true;
    }

    const auto colon = line.find(':');
    if (colon == std::string::npos || colon == 0) {
      err = "malformed HTTP header";
      return false;
    }

    const auto name = to_lower(trim(line.substr(0, colon)));
    const auto value = trim(line.substr(colon + 1));

    auto it = std::find_if(
      out.headers.begin(), out.headers.end(),
      [&](const auto & kv) {return kv.first == name;});
    if (it != out.headers.end()) {
      it->second += ", " + value;
    } else {
      out.headers.emplace_back(name, value);
    }
  }

  err = "incomplete HTTP head";
  return false;
}

std::string make_client_request(
  const std::string & host, const std::string & path,
  const std::string & key)
{
  std::string req;
  req += "GET " + (path.empty() ? std::string("/") : path) + " HTTP/1.1\r\n";
  req += "Host: " + host + "\r\n";
  req += "Upgrade: websocket\r\n";
  req += "Connection: Upgrade\r\n";
  req += "Sec-WebSocket-Key: " + key + "\r\n";
  req += "Sec-WebSocket-Version: 13\r\n";
  req += std::string("Sec-WebSocket-Protocol: ") + SUBPROTOCOL + "\r\n";
  req += "\r\n";
  return req;
}

bool check_server_response(const std::string & head, const std::string & key, std::string & err)
{
  HttpHead h;
  if (!parse_head(head, h, err)) {
    return false;
  }

  // "HTTP/1.1 101 Switching Protocols"
  if (h.start_line.compare(0, 7, "HTTP/1.") != 0 ||
    h.start_line.size() < 12 || h.start_line.compare(8, 4, " 101") != 0)
  {
    err = "server refused upgrade: " + h.start_line;
    return false;
  }
  if (to_lower(h.get("upgrade")) != "websocket" || !has_token(h.get("connection"), "upgrade")) {
    err = "not a websocket upgrade response";
    return false;
  }
  if (h.get("sec-websocket-accept") != accept_key(key)) {
    err = "bad Sec-WebSocket-Accept";
    return false;
  }
  if (!h.get("sec-websocket-extensions").empty()) {
    err = "server selected an extension we did not offer";
    return false;
  }

  // The subprotocol is optional: we offered one, the server may confirm it
  // or leave it out, but must not pick anything else.
  const auto proto = h.get("sec-websocket-protocol");
  if (!proto.empty() && to_lower(proto) != SUBPROTOCOL) {
    err = "server selected unknown subprotocol: " + proto;
    return false;
  }

  return true;
}

bool parse_client_request(
  const std::string & head, std::string & key, bool & subprotocol,
  std::string & err)
{
  HttpHead h;
  if (!parse_head(head, h, err)) {
    return false;
  }

  if (h.start_line.compare(0, 4, "GET ") != 0 ||
    h.start_line.find(" HTTP/1.1") == std::string::npos)
  {
    err = "not a HTTP/1.1 GET request";
    return false;
  }
  if (to_lower(h.get("upgrade")) != "websocket" || !has_token(h.get("connection"), "upgrade")) {
    err = "not a websocket upgrade request";
    return false;
  }
  if (trim(h.get("sec-websocket-version")) != "13") {
    err = "unsupported websocket version";
    return false;
  }

  key = h.get("sec-websocket-key");
  // 16 bytes in base64
  if (key.size() != 24) {
    err = "bad Sec-WebSocket-Key";
    return false;
  }

  subprotocol = has_token(h.get("sec-websocket-protocol"), SUBPROTOCOL);
  return true;
}

std::string make_server_response(const std::string & key, bool subprotocol)
{
  std::string resp;
  resp += "HTTP/1.1 101 Switching Protocols\r\n";
  resp += "Upgrade: websocket\r\n";
  resp += "Connection: Upgrade\r\n";
  resp += "Sec-WebSocket-Accept: " + accept_key(key) + "\r\n";
  if (subprotocol) {
    resp += std::string("Sec-WebSocket-Protocol: ") + SUBPROTOCOL + "\r\n";
  }
  resp += "\r\n";
  return resp;
}

std::string make_server_reject()
{
  return
    "HTTP/1.1 400 Bad Request\r\n"
    "Connection: close\r\n"
    "Sec-WebSocket-Version: 13\r\n"
    "Content-Length: 0\r\n"
    "\r\n";
}

size_t encode_header(
  uint8_t * out, Opcode opcode, uint64_t payload_len,
  const uint8_t * mask)
{
  size_t n = 0;
  const uint8_t mask_bit = mask ? 0x80 : 0x00;

  out[n++] = 0x80 | static_cast<uint8_t>(opcode);
  if (payload_len < 126) {
    out[n++] = mask_bit | static_cast<uint8_t>(payload_len);
  } else if (payload_len <= 0xffff) {
    out[n++] = mask_bit | 126;
    out[n++] = static_cast<uint8_t>(payload_len >> 8);
    out[n++] = static_cast<uint8_t>(payload_len);
  } else {
    out[n++] = mask_bit | 127;
    for (int i = 7; i >= 0; i--) {
      out[n++] = static_cast<uint8_t>(payload_len >> (i * 8));
    }
  }

  if (mask) {
    std::memcpy(out + n, mask, 4);
    n += 4;
  }

  return n;
}

void apply_mask(uint8_t * data, size_t len, const uint8_t * mask, size_t offset)
{
  for (size_t i = 0; i < len; i++) {
    data[i] ^= mask[(offset + i) & 3];
  }
}

Decoder::Decoder(bool expect_masked_)
: expect_masked(expect_masked_),
  state(State::header),
  in_message(false),
  hdr{},
  hdr_len(0),
  opcode(Opcode::binary),
  fin(true),
  masked(false),
  mask{},
  remaining(0),
  offset(0),
  ctl{},
  ctl_len(0)
{}

static inline bool is_control(Opcode op)
{
  return (static_cast<uint8_t>(op) & 0x8) != 0;
}

bool Decoder::parse_header(std::string & err)
{
  // caller made sure the whole header is in hdr
  const uint8_t b0 = hdr[0];
  const uint8_t b1 = hdr[1];

  if (b0 & 0x70) {
    err = "reserved bits set, extensions are not supported";
    return false;
  }

  fin = (b0 & 0x80) != 0;
  opcode = static_cast<Opcode>(b0 & 0x0f);
  masked = (b1 & 0x80) != 0;

  if (masked != expect_masked) {
    err = expect_masked ? "client frame is not masked" : "server frame is masked";
    return false;
  }

  size_t n = 2;
  uint64_t len = b1 & 0x7f;
  if (len == 126) {
    len = (uint64_t(hdr[2]) << 8) | hdr[3];
    n = 4;
  } else if (len == 127) {
    len = 0;
    for (size_t i = 0; i < 8; i++) {
      len = (len << 8) | hdr[2 + i];
    }
    n = 10;
  }

  if (masked) {
    std::memcpy(mask.data(), &hdr[n], 4);
  }

  switch (opcode) {
    case Opcode::binary:
      if (in_message) {
        err = "new data frame inside a fragmented message";
        return false;
      }
      in_message = !fin;
      break;
    case Opcode::continuation:
      if (!in_message) {
        err = "continuation frame without a message";
        return false;
      }
      in_message = !fin;
      break;
    case Opcode::text:
      err = "text frames are not supported";
      return false;
    case Opcode::close:
    case Opcode::ping:
    case Opcode::pong:
      if (!fin || len > ctl.size()) {
        err = "bad control frame";
        return false;
      }
      break;
    default:
      err = "unknown opcode";
      return false;
  }

  if (len > MAX_FRAME_SIZE) {
    err = "frame is too large";
    return false;
  }

  remaining = len;
  offset = 0;
  ctl_len = 0;
  return true;
}

bool Decoder::feed(uint8_t * data, size_t len, Events & events, std::string & err)
{
  for (;; ) {
    if (state == State::header) {
      // 2 bytes tell how long the header is
      size_t need = 2;
      if (hdr_len >= 2) {
        const uint8_t l7 = hdr[1] & 0x7f;
        need += (l7 == 126) ? 2 : (l7 == 127) ? 8 : 0;
        need += (hdr[1] & 0x80) ? 4 : 0;
      }

      if (hdr_len < need) {
        if (len == 0) {
          break;    // need more bytes
        }
        const size_t take = std::min(need - hdr_len, len);
        std::memcpy(&hdr[hdr_len], data, take);
        hdr_len += take;
        data += take;
        len -= take;
        // the length may have just become known, look again
        continue;
      }

      if (!parse_header(err)) {
        return false;
      }
      hdr_len = 0;
      state = State::payload;
      continue;
    }

    // payload
    const size_t take = static_cast<size_t>(std::min<uint64_t>(remaining, len));
    if (take > 0) {
      if (masked) {
        apply_mask(data, take, mask.data(), static_cast<size_t>(offset & 3));
      }

      if (is_control(opcode)) {
        std::memcpy(&ctl[ctl_len], data, take);
        ctl_len += take;
      } else {
        events.on_ws_data(data, take);
      }

      data += take;
      len -= take;
      remaining -= take;
      offset += take;
    }

    if (remaining > 0) {
      break;    // need more bytes
    }

    state = State::header;
    switch (opcode) {
      case Opcode::ping:
        events.on_ws_ping(ctl.data(), ctl_len);
        break;
      case Opcode::close:
        events.on_ws_close();
        // nothing is expected after a close frame
        return true;
      default:
        break;
    }
  }

  return true;
}

}  // namespace ws
}  // namespace mavconn
