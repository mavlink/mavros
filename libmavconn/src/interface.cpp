//
// libmavconn
// Copyright 2013,2014,2015,2016,2021 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//
/**
 * @brief MAVConn class interface
 * @file interface.cpp
 * @author Vladimir Ermakov <vooon341@gmail.com>
 *
 * @addtogroup mavconn
 * @{
 */

#include <algorithm>
#include <cassert>
#include <cctype>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>

#include "encoding.hpp"
#include "mavconn/console_bridge_compat.hpp"
#include "mavconn/interface.hpp"
#include "mavconn/msgbuffer.hpp"
#include "mavconn/serial.hpp"
#include "mavconn/tcp.hpp"
#include "mavconn/udp.hpp"

namespace mavconn
{
#define PFX "mavconn: "

using mavlink::mavlink_message_t;
using mavlink::mavlink_status_t;

// static members
std::once_flag MAVConnInterface::init_flag;
std::unordered_map<mavlink::msgid_t,
  const mavlink::mavlink_msg_entry_t *>
MAVConnInterface::message_entries {};
std::atomic<size_t> MAVConnInterface::conn_id_counter {0};

MAVConnInterface::MAVConnInterface(uint8_t system_id, uint8_t component_id)
: sys_id(system_id),
  comp_id(component_id),
  m_rx_parse_status{},
  m_buffer{},
  m_rx_status{},
  m_tx_status{},
  m_rx_signing{},
  m_tx_signing{},
  m_rx_signing_streams{},
  signing_enabled(false),
  m_rx_signing_timestamp_floor{0},
  tx_total_bytes(0),
  rx_total_bytes(0),
  tx_dropped_msgs(0),
  last_tx_total_bytes(0),
  last_rx_total_bytes(0),
  last_iostat(steady_clock::now())
{
  conn_id = conn_id_counter.fetch_add(1);
  std::call_once(init_flag, init_msg_entry);
}

mavlink_status_t MAVConnInterface::get_status()
{
  return m_rx_status;
}

MAVConnInterface::IOStat MAVConnInterface::get_iostat()
{
  std::lock_guard<std::mutex> lock(iostat_mutex);
  IOStat stat;

  stat.tx_total_bytes = tx_total_bytes;
  stat.rx_total_bytes = rx_total_bytes;
  stat.tx_dropped_msgs = tx_dropped_msgs;

  auto d_tx = stat.tx_total_bytes - last_tx_total_bytes;
  auto d_rx = stat.rx_total_bytes - last_rx_total_bytes;
  last_tx_total_bytes = stat.tx_total_bytes;
  last_rx_total_bytes = stat.rx_total_bytes;

  auto now = steady_clock::now();
  auto dt = now - last_iostat;
  last_iostat = now;

  const float dt_s = std::chrono::duration<float>(dt).count();
  if (dt_s > 0.0f) [[likely]] {  // NOLINT(readability/braces)
    stat.tx_speed = d_tx / dt_s;
    stat.rx_speed = d_rx / dt_s;
  } else {
    stat.tx_speed = 0.0f;
    stat.rx_speed = 0.0f;
  }

  return stat;
}

void MAVConnInterface::iostat_tx_add(size_t bytes)
{
  tx_total_bytes += bytes;
}

void MAVConnInterface::iostat_rx_add(size_t bytes)
{
  rx_total_bytes += bytes;
}

void MAVConnInterface::iostat_tx_dropped(const char * pfx)
{
  // A link that does not keep up drops one message for each one sent.
  const size_t count = ++tx_dropped_msgs;
  if (count % MAX_TXQ_SIZE == 1) {
    CONSOLE_BRIDGE_logWarn(
      "%s%zu: send queue is full, oldest message dropped (%zu so far)", pfx, conn_id, count);
  }
}

void MAVConnInterface::parse_buffer(
  const char * pfx, uint8_t * buf, const size_t bufsize,
  size_t bytes_received)
{
  mavlink::mavlink_message_t message;

  assert(bufsize >= bytes_received);

  iostat_rx_add(bytes_received);
  refresh_rx_signing_timestamp();
  for (; bytes_received > 0; bytes_received--) {
    auto c = *buf++;

    auto msg_received = static_cast<Framing>(mavlink::mavlink_frame_char_buffer(
        &m_buffer, &m_rx_parse_status, c,
        &message, &m_rx_status));

    if (msg_received != Framing::incomplete) {
      if (msg_received == Framing::ok &&
        (message.incompat_flags & MAVLINK_IFLAG_SIGNED))
      {
        record_signing_rx_timestamp();
      }
      log_recv(pfx, message, msg_received);
      emit_message(PEER_ANY, &message, msg_received);
    }
  }
}

void MAVConnInterface::reset_rx_parser()
{
  m_rx_parse_status.parse_state = mavlink::MAVLINK_PARSE_STATE_IDLE;
}

void MAVConnInterface::emit_message(
  PeerId peer, const mavlink::mavlink_message_t * message, Framing framing)
{
  if (peer_message_received_cb) {
    peer_message_received_cb(peer, message, framing);
  }
  if (message_received_cb) {
    message_received_cb(message, framing);
  }
}

void MAVConnInterface::emit_peer_event(PeerId peer, PeerEvent event)
{
  if (peer_event_cb) {
    peer_event_cb(peer, event);
  }
}

void MAVConnInterface::parse_buffer(
  RxParser & parser, PeerId peer, const char * pfx, const uint8_t * buf,
  size_t bytes_received, const FirstValidCb & on_first_valid)
{
  mavlink::mavlink_message_t message;
  bool unproven = static_cast<bool>(on_first_valid);

  // Signing is configured per link, the parser state only borrows it.
  parser.status.signing = m_rx_parse_status.signing;
  parser.status.signing_streams = m_rx_parse_status.signing_streams;
  refresh_rx_signing_timestamp();

  for (; bytes_received > 0; bytes_received--) {
    auto c = *buf++;

    auto msg_received = static_cast<Framing>(mavlink::mavlink_frame_char_buffer(
        &parser.buffer, &parser.status, c,
        &message, &m_rx_status));

    if (msg_received == Framing::incomplete) {
      continue;
    }
    if (msg_received == Framing::ok &&
      (message.incompat_flags & MAVLINK_IFLAG_SIGNED))
    {
      record_signing_rx_timestamp();
    }

    if (unproven && msg_received == Framing::ok) {
      if (!on_first_valid(peer)) {
        return;
      }
      unproven = false;
    }

    log_recv(pfx, message, msg_received);
    emit_message(peer, &message, msg_received);
  }
}

void MAVConnInterface::log_recv(const char * pfx, mavlink_message_t & msg, Framing framing)
{
  const char * framing_str =
    (framing == Framing::ok) ? "OK" : (framing == Framing::bad_crc) ? "!CRC" :
    (framing == Framing::bad_signature) ? "!SIG" :
    "ERR";

  const char * proto_version_str = (msg.magic == MAVLINK_STX) ? "v2.0" : "v1.0";

  CONSOLE_BRIDGE_logDebug(
    "%s%zu: recv: %s %4s Message-Id: %u [%u bytes] IDs: %u.%u Seq: %u",
    pfx, conn_id,
    proto_version_str,
    framing_str,
    msg.msgid, msg.len, msg.sysid, msg.compid, msg.seq);
}

void MAVConnInterface::log_send(const char * pfx, const mavlink_message_t * msg)
{
  const char * proto_version_str = (msg->magic == MAVLINK_STX) ? "v2.0" : "v1.0";

  CONSOLE_BRIDGE_logDebug(
    "%s%zu: send: %s Message-Id: %u [%u bytes] IDs: %u.%u Seq: %u",
    pfx, conn_id,
    proto_version_str,
    msg->msgid, msg->len, msg->sysid, msg->compid, msg->seq);
}

void MAVConnInterface::log_send_obj(const char * pfx, const mavlink::Message & msg)
{
  CONSOLE_BRIDGE_logDebug("%s%zu: send: %s", pfx, conn_id, msg.to_yaml().c_str());
}

void MAVConnInterface::send_message_ignore_drop(const mavlink::mavlink_message_t * msg)
{
  try {
    send_message(msg);
  } catch (std::length_error & e) {
    CONSOLE_BRIDGE_logError(
      PFX "%zu: DROPPED Message-Id %u [%u bytes] IDs: %u.%u Seq: %u: %s",
      conn_id,
      msg->msgid, msg->len, msg->sysid, msg->compid, msg->seq,
      e.what());
  }
}

void MAVConnInterface::send_message_to_ignore_drop(
  PeerId peer, const mavlink::mavlink_message_t * msg)
{
  try {
    send_message_to(peer, msg);
  } catch (std::length_error & e) {
    CONSOLE_BRIDGE_logError(
      PFX "%zu: DROPPED Message-Id %u [%u bytes] IGNORING ERROR: %s",
      conn_id, msg->msgid, msg->len, e.what());
  }
}

void MAVConnInterface::send_message_ignore_drop(const mavlink::Message & msg, uint8_t source_compid)
{
  try {
    send_message(msg, source_compid);
  } catch (std::length_error & e) {
    CONSOLE_BRIDGE_logError(
      PFX "%zu: DROPPED Message %s: %s",
      conn_id,
      msg.get_name().c_str(),
      e.what());
  }
}

void MAVConnInterface::set_protocol_version(Protocol pver)
{
  if (pver == Protocol::V10 && signing_enabled) {
    CONSOLE_BRIDGE_logError(
      PFX "%zu: MAVLink v1.0 cannot be used with signing, keeping v2.0", conn_id);
    return;
  }
  if (pver == Protocol::V10) {
    m_tx_status.flags |= MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
    m_rx_status.flags |= MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
    m_rx_parse_status.flags |= MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
  } else {
    m_tx_status.flags &= ~(MAVLINK_STATUS_FLAG_OUT_MAVLINK1);
    m_rx_status.flags &= ~(MAVLINK_STATUS_FLAG_OUT_MAVLINK1);
    m_rx_parse_status.flags &= ~(MAVLINK_STATUS_FLAG_OUT_MAVLINK1);
  }
}

Protocol MAVConnInterface::get_protocol_version()
{
  if (m_tx_status.flags & MAVLINK_STATUS_FLAG_OUT_MAVLINK1) {
    return Protocol::V10;
  } else {
    return Protocol::V20;
  }
}

uint64_t MAVConnInterface::default_signing_timestamp()
{
  constexpr auto mavlink_signing_epoch = std::chrono::sys_days {std::chrono::year(2015) /
    std::chrono::January / 1};
  auto now = std::chrono::system_clock::now();
  if (now < mavlink_signing_epoch) {
    now = mavlink_signing_epoch;
  }

  const auto delta_us = std::chrono::duration_cast<std::chrono::microseconds>(
    now - mavlink_signing_epoch).count();
  return static_cast<uint64_t>(delta_us / 10);
}

void MAVConnInterface::prepare_signing_send()
{
  if (!signing_enabled) {
    return;
  }
  auto timestamp = m_tx_signing.timestamp;
  const auto now = default_signing_timestamp();
  if (now > timestamp) {
    timestamp = now;
  }
  const auto floor = m_rx_signing_timestamp_floor.load(std::memory_order_relaxed);
  if (floor > timestamp) {
    timestamp = floor;
  }
  m_tx_signing.timestamp = timestamp;
}

void MAVConnInterface::refresh_rx_signing_timestamp()
{
  if (!signing_enabled) {
    return;
  }
  const auto now = default_signing_timestamp();
  if (now > m_rx_signing.timestamp) {
    m_rx_signing.timestamp = now;
  }
}

void MAVConnInterface::record_signing_rx_timestamp()
{
  if (!signing_enabled) {
    return;
  }
  const auto timestamp = m_rx_signing.timestamp;
  auto floor = m_rx_signing_timestamp_floor.load(std::memory_order_relaxed);
  while (timestamp > floor &&
    !m_rx_signing_timestamp_floor.compare_exchange_weak(
      floor, timestamp, std::memory_order_relaxed))
  {
  }
}

void MAVConnInterface::apply_signing_config(bool sign_outgoing, uint8_t link_id, uint64_t timestamp)
{
  // Signing requires MAVLink v2; never fall back to unsigned v1 output.
  m_tx_status.flags &= ~MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
  m_rx_status.flags &= ~MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
  m_rx_parse_status.flags &= ~MAVLINK_STATUS_FLAG_OUT_MAVLINK1;

  m_tx_signing.flags = sign_outgoing ? MAVLINK_SIGNING_FLAG_SIGN_OUTGOING : 0;
  m_tx_signing.link_id = link_id;
  m_tx_signing.timestamp = timestamp;
  m_tx_signing.last_status = mavlink::MAVLINK_SIGNING_STATUS_NONE;

  m_rx_signing.flags = sign_outgoing ? MAVLINK_SIGNING_FLAG_SIGN_OUTGOING : 0;
  m_rx_signing.link_id = link_id;
  m_rx_signing.timestamp = timestamp;
  m_rx_signing.last_status = mavlink::MAVLINK_SIGNING_STATUS_NONE;

  m_rx_signing_streams = {};
  m_rx_signing_timestamp_floor.store(0, std::memory_order_relaxed);

  m_tx_status.signing = &m_tx_signing;
  m_rx_parse_status.signing = &m_rx_signing;
  m_rx_parse_status.signing_streams = &m_rx_signing_streams;
  m_rx_status.signing = &m_rx_signing;
  m_rx_status.signing_streams = &m_rx_signing_streams;

  signing_enabled = true;
}

void MAVConnInterface::setup_signing(
  const std::array<uint8_t, 32> & secret_key,
  bool sign_outgoing,
  uint8_t link_id,
  std::optional<uint64_t> initial_timestamp)
{
  std::memcpy(m_tx_signing.secret_key, secret_key.data(), secret_key.size());
  std::memcpy(m_rx_signing.secret_key, secret_key.data(), secret_key.size());

  const auto timestamp = initial_timestamp.value_or(default_signing_timestamp());
  apply_signing_config(sign_outgoing, link_id, timestamp);
}

void MAVConnInterface::disable_signing()
{
  m_tx_signing = {};
  m_rx_signing = {};
  m_rx_signing_streams = {};
  m_rx_signing_timestamp_floor.store(0, std::memory_order_relaxed);

  m_tx_status.signing = nullptr;
  m_tx_status.signing_streams = nullptr;
  m_rx_parse_status.signing = nullptr;
  m_rx_parse_status.signing_streams = nullptr;
  m_rx_status.signing = nullptr;
  m_rx_status.signing_streams = nullptr;

  signing_enabled = false;
}

void MAVConnInterface::set_accept_unsigned_callback(mavlink::mavlink_accept_unsigned_t cb)
{
  m_tx_signing.accept_unsigned_callback = cb;
  m_rx_signing.accept_unsigned_callback = cb;
}

void MAVConnInterface::copy_signing_to(MAVConnInterface & target) const
{
  if (!signing_enabled) {
    return;
  }

  std::array<uint8_t, 32> key {};
  std::memcpy(key.data(), m_tx_signing.secret_key, key.size());
  const bool sign_outgoing =
    (m_tx_signing.flags & MAVLINK_SIGNING_FLAG_SIGN_OUTGOING) != 0;
  // Fresh timestamp for the accepted client, its signing state is its own.
  target.setup_signing(key, sign_outgoing, m_tx_signing.link_id);
  target.set_accept_unsigned_callback(m_rx_signing.accept_unsigned_callback);
}

/**
 * Parse host:port pairs
 */
static void url_parse_host(
  const std::string & host,
  std::string & host_out, int & port_out,
  const std::string & def_host, const int def_port,
  const char * value_name = "port", const int max_value =
  std::numeric_limits<uint16_t>::max())
{
  auto parse_int_in_range = [value_name](const std::string & value, int min, int max) {
      size_t pos = 0;
      int parsed = 0;
      const std::string err = std::string("invalid ") + value_name + " value: '" + value + "'";
      try {
        parsed = std::stoi(value, &pos);
      } catch (const std::exception &) {
        throw DeviceError("url", err.c_str());
      }

      if (pos != value.size() || parsed < min || parsed > max) {
        throw DeviceError("url", err.c_str());
      }

      return parsed;
    };

  std::string port;

  // IPv6 literal: [addr] or [addr]:port, the brackets keep its colons apart
  // from the one before the port
  if (!host.empty() && host.front() == '[') {
    const auto close = host.find(']');
    if (close == std::string::npos || close == 1) {
      throw DeviceError("url", "invalid IPv6 address, expected [addr]:port");
    }

    host_out = host.substr(1, close - 1);
    if (close + 1 == host.size()) {
      port_out = def_port;
    } else if (host[close + 1] == ':') {
      port_out = parse_int_in_range(host.substr(close + 2), 1, max_value);
    } else {
      throw DeviceError("url", "invalid IPv6 address, expected [addr]:port");
    }
    return;
  }

  auto sep_it = std::find(host.begin(), host.end(), ':');
  if (sep_it == host.end()) {
    // host
    if (!host.empty()) {
      host_out = host;
      port_out = def_port;
    } else {
      host_out = def_host;
      port_out = def_port;
    }
    return;
  }

  if (sep_it == host.begin()) {
    // :port
    host_out = def_host;
  } else {
    // host:port
    host_out.assign(host.begin(), sep_it);
  }

  port.assign(sep_it + 1, host.end());
  port_out = parse_int_in_range(port, 1, max_value);
}

using QueryArgs = std::map<std::string, std::string>;

static std::optional<bool> parse_bool(const std::string & value)
{
  if (value == "on" || value == "true" || value == "1") {
    return true;
  }
  if (value == "off" || value == "false" || value == "0") {
    return false;
  }
  return std::nullopt;
}

/**
 * Parse ?ids=sid,cid[&key=value...]
 *
 * @param[out] args    if given, receives the arguments other than ids.
 *                     Otherwise such arguments are reported as unknown.
 * @param[out] signing if given, receives signing options from the query.
 */
static void url_parse_query(
  const std::string & query, uint8_t & sysid, uint8_t & compid,
  QueryArgs * args = nullptr, SigningOptions * signing = nullptr)
{
  auto parse_uint8_value = [](const std::string & value, const char * field) {
      size_t pos = 0;
      int parsed = 0;
      const std::string err = std::string("invalid ") + field + " value: '" + value + "'";
      try {
        parsed = std::stoi(value, &pos);
      } catch (const std::exception &) {
        throw DeviceError("url", err.c_str());
      }

      if (pos != value.size() || parsed < 0 || parsed > std::numeric_limits<uint8_t>::max()) {
        throw DeviceError("url", err.c_str());
      }

      return static_cast<uint8_t>(parsed);
    };

  size_t pos = 0;
  while (pos < query.size()) {
    auto end = query.find('&', pos);
    if (end == std::string::npos) {
      end = query.size();
    }

    const std::string item = query.substr(pos, end - pos);
    pos = end + 1;
    if (item.empty()) {
      continue;
    }

    const auto eq = item.find('=');
    const std::string name = item.substr(0, eq);
    const std::string value = (eq == std::string::npos) ? "" : item.substr(eq + 1);

    if (name == "ids") {
      const auto comma = value.find(',');
      if (comma == std::string::npos) {
        CONSOLE_BRIDGE_logError(PFX "URL: no comma in ids= query");
        continue;
      }

      sysid = parse_uint8_value(value.substr(0, comma), "system id");
      compid = parse_uint8_value(value.substr(comma + 1), "component id");

      CONSOLE_BRIDGE_logDebug(PFX "URL: found system/component id = [%u, %u]", sysid, compid);
    } else if (signing && name == "signing_key") {
      if (value.empty()) {
        throw DeviceError("url", "signing_key= requires a file path");
      }
      const bool looks_like_key = value.size() == 64 &&
        std::all_of(value.begin(), value.end(), [](unsigned char c) {
          return std::isxdigit(c) != 0;
        });
      if (looks_like_key) {
        throw DeviceError("url", "signing_key= requires a file path, not key data");
      }
      signing->key_file = value;
    } else if (signing && name == "signing_link_id") {
      signing->link_id = parse_uint8_value(value, "signing_link_id");
    } else if (signing && name == "accept_unsigned") {
      const auto parsed = parse_bool(value);
      if (!parsed) {
        throw DeviceError(
          "url", "accept_unsigned= should be a boolean ('on' or 'off')");
      }
      signing->accept_unsigned = *parsed;
    } else if (args) {
      (*args)[name] = value;
    } else {
      CONSOLE_BRIDGE_logWarn(PFX "URL: unknown query argument: %s", name.c_str());
    }
  }
}

/**
 * Take ?max_peers=N out of the arguments.
 */
static size_t url_parse_max_peers(QueryArgs & args, size_t def_value)
{
  auto it = args.find("max_peers");
  if (it == args.end()) {
    return def_value;
  }

  const std::string value = it->second;
  args.erase(it);

  size_t pos = 0;
  int parsed = 0;
  const std::string err = "invalid max_peers value: '" + value + "'";
  try {
    parsed = std::stoi(value, &pos);
  } catch (const std::exception &) {
    throw DeviceError("url", err.c_str());
  }

  // peer ids are 16 bit
  if (pos != value.size() || parsed < 1 || parsed > std::numeric_limits<PeerId>::max() - 1) {
    throw DeviceError("url", err.c_str());
  }

  return static_cast<size_t>(parsed);
}

/**
 * Take ?batch=on|off|<bytes> out of the arguments: the largest UDP datagram
 * made of several messages, 0 when each message gets its own.
 */
static size_t url_parse_batch(QueryArgs & args)
{
  auto it = args.find("batch");
  if (it == args.end()) {
    return 0;
  }

  const std::string value = it->second;
  args.erase(it);

  if (const auto parsed = parse_bool(value)) {
    return *parsed ? MAVConnUDP::MAX_BATCH_SIZE : 0;
  }

  size_t pos = 0;
  int parsed = 0;
  const std::string err = "invalid batch value: '" + value + "'";
  try {
    parsed = std::stoi(value, &pos);
  } catch (const std::exception &) {
    throw DeviceError("url", err.c_str());
  }

  // no point below one full frame, and no fragmentation above the limit
  if (pos != value.size() || parsed < MAVLINK_MAX_PACKET_LEN ||
    static_cast<size_t>(parsed) > MAVConnUDP::MAX_BATCH_SIZE)
  {
    throw DeviceError("url", err.c_str());
  }

  return static_cast<size_t>(parsed);
}

static void url_warn_unknown(const QueryArgs & args)
{
  for (const auto & kv : args) {
    CONSOLE_BRIDGE_logWarn(PFX "URL: unknown query argument: %s", kv.first.c_str());
  }
}

static bool accept_unsigned_strict(
  const mavlink::mavlink_status_t * status, uint32_t msgid)
{
  // Only a genuinely unsigned frame with a good CRC: the parser also calls
  // this callback for a frame with a bad signature.
  if (!status || status->msg_received != static_cast<uint8_t>(Framing::ok)) {
    return false;
  }
  // SiK radios inject RADIO_STATUS unsigned into the stream.
  return msgid == mavlink::common::msg::RADIO_STATUS::MSG_ID;
}

static bool accept_unsigned_all(
  const mavlink::mavlink_status_t * status, uint32_t msgid)
{
  (void)msgid;
  return status && status->msg_received == static_cast<uint8_t>(Framing::ok);
}

static std::array<uint8_t, 32> load_signing_key(const std::string & path)
{
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    throw DeviceError("signing_key", "cannot open key file '" + path + "'");
  }

  std::string content;
  char chunk[256];
  while (file) {
    file.read(chunk, sizeof(chunk));
    content.append(chunk, static_cast<size_t>(file.gcount()));
    if (content.size() > 1024) {
      break;
    }
  }
  if (file.bad()) {
    throw DeviceError("signing_key", "cannot read key file '" + path + "'");
  }

  auto not_space = [](unsigned char c) {return !std::isspace(c);};
  auto first = std::find_if(content.begin(), content.end(), not_space);
  auto last = std::find_if(content.rbegin(), content.rend(), not_space).base();
  if (first >= last) {
    throw DeviceError(
      "signing_key", "key file '" + path + "' must contain 64 hex characters");
  }

  const auto first_pos = static_cast<size_t>(first - content.begin());
  const auto hex_len = static_cast<size_t>(last - first);
  std::array<uint8_t, 32> key {};
  if (!hex_decode(
      std::string_view(content.data() + first_pos, hex_len), key.data(), key.size()))
  {
    throw DeviceError(
      "signing_key", "key file '" + path + "' must contain 64 hex characters");
  }
  return key;
}

static MAVConnInterface::Ptr apply_signing_options(
  MAVConnInterface::Ptr ptr, const SigningOptions & defaults, const SigningOptions & url_options)
{
  if (!ptr) {
    return ptr;
  }

  SigningOptions merged = defaults;
  if (url_options.key_file) {
    merged.key_file = url_options.key_file;
  }
  if (url_options.link_id) {
    merged.link_id = url_options.link_id;
  }
  if (url_options.accept_unsigned) {
    merged.accept_unsigned = url_options.accept_unsigned;
  }
  if (!merged.key_file) {
    if (url_options.link_id || url_options.accept_unsigned) {
      throw DeviceError("url", "signing_link_id and accept_unsigned require signing_key");
    }
    return ptr;
  }

  const auto key = load_signing_key(*merged.key_file);
  ptr->setup_signing(key, true, merged.link_id.value_or(0));
  ptr->set_accept_unsigned_callback(
    merged.accept_unsigned.value_or(false) ?
    accept_unsigned_all : accept_unsigned_strict);
  return ptr;
}

/**
 * What runs over the TCP connection, from the URL scheme and query:
 * ws / wss schemes, ?cert=&key=&ca=&verify=
 */
static TCPOptions url_parse_tcp_options(
  bool websocket, bool tls, bool server, const std::string & path, QueryArgs & args)
{
  TCPOptions options;
  options.websocket = websocket;
  options.tls = tls;
  if (!path.empty()) {
    options.path = path;
  }

  auto take = [&args](const char * name, std::string & out) {
      auto it = args.find(name);
      if (it != args.end()) {
        out = it->second;
        args.erase(it);
      }
    };

  if (tls) {
    std::string verify;

    // file paths only: the URL ends up in logs and parameters
    take("cert", options.tls_cert);
    take("key", options.tls_key);
    take("ca", options.tls_ca);
    take("verify", verify);
    if (!server) {
      take("server_name", options.tls_server_name);
    }

    if (!verify.empty() && verify != "peer" && verify != "none") {
      throw DeviceError("url", "verify= should be 'peer' or 'none'");
    }
    if (server) {
      // asking clients for a certificate is a choice of its own, ca= does not imply it
      options.tls_verify_client = verify == "peer";
    } else {
      options.tls_verify = verify != "none";
    }
  }

  if (server) {
    options.max_peers = url_parse_max_peers(args, TCPOptions::DEFAULT_MAX_PEERS);
  }

  url_warn_unknown(args);

  return options;
}

static MAVConnInterface::Ptr url_parse_serial(
  const std::string & path, const std::string & query,
  uint8_t system_id, uint8_t component_id, bool hwflow, asio::io_context * shared_io,
  SigningOptions & signing)
{
  std::string file_path;
  int baudrate;

  // /dev/ttyACM0:57600
  url_parse_host(
    path, file_path, baudrate, MAVConnSerial::DEFAULT_DEVICE,
    MAVConnSerial::DEFAULT_BAUDRATE, "baudrate", std::numeric_limits<int>::max());
  url_parse_query(query, system_id, component_id, nullptr, &signing);

  return std::make_shared<MAVConnSerial>(
    system_id, component_id,
    file_path, baudrate, hwflow, shared_io);
}

static MAVConnInterface::Ptr url_parse_udp(
  const std::string & hosts, const std::string & query,
  uint8_t system_id, uint8_t component_id, bool is_udpb, bool permanent_broadcast,
  asio::io_context * shared_io, SigningOptions & signing)
{
  std::string bind_pair, remote_pair;
  std::string bind_host, remote_host;
  int bind_port, remote_port;
  QueryArgs args;

  auto sep_it = std::find(hosts.begin(), hosts.end(), '@');
  if (sep_it == hosts.end()) {
    CONSOLE_BRIDGE_logError(PFX "UDP URL should contain @!");
    throw DeviceError("url", "UDP separator not found");
  }

  bind_pair.assign(hosts.begin(), sep_it);
  remote_pair.assign(sep_it + 1, hosts.end());

  // udp://0.0.0.0:14555@:14550
  url_parse_host(bind_pair, bind_host, bind_port, "0.0.0.0", MAVConnUDP::DEFAULT_BIND_PORT);
  url_parse_host(
    remote_pair, remote_host, remote_port, MAVConnUDP::DEFAULT_REMOTE_HOST,
    MAVConnUDP::DEFAULT_REMOTE_PORT);
  url_parse_query(query, system_id, component_id, &args, &signing);
  const auto max_peers = url_parse_max_peers(args, MAVConnUDP::DEFAULT_MAX_PEERS);
  const auto batch_size = url_parse_batch(args);
  url_warn_unknown(args);

  if (is_udpb) {
    remote_host =
      permanent_broadcast ? MAVConnUDP::PERMANENT_BROADCAST_REMOTE_HOST : MAVConnUDP::
      BROADCAST_REMOTE_HOST;
  }

  return std::make_shared<MAVConnUDP>(
    system_id, component_id,
    bind_host, bind_port,
    remote_host, remote_port, shared_io, max_peers, batch_size);
}

static MAVConnInterface::Ptr url_parse_tcp_client(
  const std::string & host, const std::string & path, const std::string & query,
  uint8_t system_id, uint8_t component_id, bool websocket, bool tls,
  asio::io_context * shared_io, SigningOptions & signing)
{
  std::string server_host;
  int server_port;
  QueryArgs args;

  // tcp://localhost:5760
  // wss://example.org:5760/mavlink?ca=/etc/mavros/ca.pem
  url_parse_host(host, server_host, server_port, "localhost", 5760);
  url_parse_query(query, system_id, component_id, &args, &signing);
  const auto options = url_parse_tcp_options(websocket, tls, false, path, args);

  return std::make_shared<MAVConnTCPClient>(
    system_id, component_id,
    server_host, server_port, shared_io, options);
}

static MAVConnInterface::Ptr url_parse_tcp_server(
  const std::string & host, const std::string & query,
  uint8_t system_id, uint8_t component_id, bool websocket, bool tls,
  asio::io_context * shared_io, SigningOptions & signing)
{
  std::string bind_host;
  int bind_port;
  QueryArgs args;

  // tcp-l://0.0.0.0:5760
  // wss-l://0.0.0.0:5760/?cert=/etc/mavros/cert.pem&key=/etc/mavros/key.pem
  url_parse_host(host, bind_host, bind_port, "0.0.0.0", 5760);
  url_parse_query(query, system_id, component_id, &args, &signing);
  const auto options = url_parse_tcp_options(websocket, tls, true, "", args);

  return std::make_shared<MAVConnTCPServer>(
    system_id, component_id,
    bind_host, bind_port, shared_io, options);
}

MAVConnInterface::Ptr MAVConnInterface::open_url_no_connect(
  std::string url,
  uint8_t system_id,
  uint8_t component_id,
  asio::io_context * shared_io,
  const SigningOptions & signing_defaults)
{
  /* Based on code found here:
   * http://stackoverflow.com/questions/2616011/easy-way-to-parse-a-url-in-c-cross-platform
   */

  const std::string proto_end("://");
  std::string proto;
  std::string host;
  std::string path;
  std::string query;
  SigningOptions url_signing;

  auto proto_it = std::search(
    url.begin(), url.end(),
    proto_end.begin(), proto_end.end());
  if (proto_it == url.end()) {
    // looks like file path
    CONSOLE_BRIDGE_logDebug(PFX "URL: %s: looks like file path", url.c_str());
    return apply_signing_options(
      url_parse_serial(url, "", system_id, component_id, false, shared_io, url_signing),
      signing_defaults, url_signing);
  }

  // copy protocol
  proto.reserve(std::distance(url.begin(), proto_it));
  std::transform(
    url.begin(), proto_it,
    std::back_inserter(proto),
    std::ref(tolower));

  // copy host
  std::advance(proto_it, proto_end.length());
  // the host ends at the path or, when there is none, at the query
  auto path_it = std::find_if(proto_it, url.end(), [](char c) {return c == '/' || c == '?';});
  std::transform(
    proto_it, path_it,
    std::back_inserter(host),
    std::ref(tolower));

  // copy path, and query if exists
  auto query_it = std::find(path_it, url.end(), '?');
  path.assign(path_it, query_it);
  if (query_it != url.end()) {
    ++query_it;
  }
  query.assign(query_it, url.end());

  CONSOLE_BRIDGE_logDebug(
    PFX "URL: %s: proto: %s, host: %s, path: %s, query: %s",
    url.c_str(), proto.c_str(), host.c_str(),
    path.c_str(), query.c_str());

  MAVConnInterface::Ptr interface_ptr;

  if (proto == "udp") {
    interface_ptr = url_parse_udp(
      host, query, system_id, component_id, false, false, shared_io, url_signing);
  } else if (proto == "udp-b") {
    interface_ptr = url_parse_udp(
      host, query, system_id, component_id, true, false, shared_io, url_signing);
  } else if (proto == "udp-pb") {
    interface_ptr = url_parse_udp(
      host, query, system_id, component_id, true, true, shared_io, url_signing);
  } else if (proto == "tcp" || proto == "ws" || proto == "wss") {
    interface_ptr = url_parse_tcp_client(
      host, path, query, system_id, component_id,
      proto != "tcp", proto == "wss", shared_io, url_signing);
  } else if (proto == "tcp-l" || proto == "ws-l" || proto == "wss-l") {
    interface_ptr = url_parse_tcp_server(
      host, query, system_id, component_id,
      proto != "tcp-l", proto == "wss-l", shared_io, url_signing);
  } else if (proto == "serial") {
    interface_ptr = url_parse_serial(
      path, query, system_id, component_id, false, shared_io, url_signing);
  } else if (proto == "serial-hwfc") {
    interface_ptr = url_parse_serial(
      path, query, system_id, component_id, true, shared_io, url_signing);
  } else {
    throw DeviceError("url", "Unknown URL type");
  }

  return apply_signing_options(interface_ptr, signing_defaults, url_signing);
}

MAVConnInterface::Ptr MAVConnInterface::open_url(
  std::string url,
  uint8_t system_id,
  uint8_t component_id,
  const ReceivedCb & cb_handle_message,
  const ClosedCb & cb_handle_closed_port,
  asio::io_context * shared_io)
{
  auto interface_ptr = open_url_no_connect(url, system_id, component_id, shared_io);
  if (interface_ptr) {
    if (!cb_handle_message) {
      CONSOLE_BRIDGE_logWarn(
        PFX "You did not provide message handling callback to open_url(), "
        "It is unsafe to set it later.");
    }
    interface_ptr->connect(cb_handle_message, cb_handle_closed_port);
  }

  return interface_ptr;
}

}       // namespace mavconn
