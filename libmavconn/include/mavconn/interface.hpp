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
 * @file interface.h
 * @author Vladimir Ermakov <vooon341@gmail.com>
 *
 * @addtogroup mavconn
 * @{
 *  @brief MAVConn connection handling library
 *
 *  This lib provide simple interface to MAVLink enabled devices
 *  such as autopilots.
 */

#pragma once
#ifndef MAVCONN__INTERFACE_HPP_
#define MAVCONN__INTERFACE_HPP_

#include <atomic>
#include <array>
#include <cassert>
#include <chrono>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <unordered_map>
#include <vector>

#include <asio.hpp>
#include <mavconn/mavlink_dialect.hpp>

namespace mavconn
{
using steady_clock = std::chrono::steady_clock;

//! Same as @p mavlink::common::MAV_COMPONENT::COMP_ID_UDP_BRIDGE
static constexpr auto MAV_COMP_ID_UDP_BRIDGE = 240;

//! Rx packer framing status. (same as @p mavlink::mavlink_framing_t)
enum class Framing : uint8_t
{
  incomplete = mavlink::MAVLINK_FRAMING_INCOMPLETE,
  ok = mavlink::MAVLINK_FRAMING_OK,
  bad_crc = mavlink::MAVLINK_FRAMING_BAD_CRC,
  bad_signature = mavlink::MAVLINK_FRAMING_BAD_SIGNATURE,
};

//! MAVLink protocol version
enum class Protocol : uint8_t
{
  V10 = 1,   //!< MAVLink v1.0
  V20 = 2    //!< MAVLink v2.0
};

/**
 * @brief MAVLink v2 signing options from a connection URL or defaults.
 *
 * A missing field keeps the value from the other source: URL options override
 * defaults field by field.
 */
struct SigningOptions
{
  std::optional<std::string> key_file;
  std::optional<uint8_t> link_id;
  std::optional<bool> accept_unsigned;
};

/**
 * @brief Identifies one remote party of a link.
 *
 * A link may talk to several peers: a TCP server to every accepted client, a
 * UDP socket to every remote address. Links with a single remote (serial, TCP
 * client) only use PEER_ANY.
 *
 * Ids are unique within a link while the peer exists.
 */
using PeerId = uint16_t;

/**
 * As a source: the link itself, or a sender that is not a peer (yet).
 * As a destination: every peer of the link.
 */
static constexpr PeerId PEER_ANY = 0;

enum class PeerEvent : uint8_t
{
  opened = 0,   //!< peer appeared: client accepted, remote learned, link connected
  closed = 1,   //!< peer is gone, its id will not be used any more
};

//! Description of a peer, for diagnostics.
struct PeerInfo
{
  PeerId id;
  std::string address;
  bool fixed;       //!< configured or tied to a connection, cannot be dropped
};

/**
 * @brief Common exception for communication error
 */
class DeviceError : public std::runtime_error
{
public:
  /**
   * @brief Construct error.
   */
  template<typename T>
  DeviceError(const char * module, T msg)
  : std::runtime_error(make_message(module, msg))
  {
  }

  template<typename T>
  static std::string make_message(const char * module, T msg)
  {
    std::ostringstream ss;
    ss << "DeviceError:" << module << ":" << msg_to_string(msg);
    return ss.str();
  }

  static std::string msg_to_string(const char * description)
  {
    return description;
  }

  static std::string msg_to_string(const std::string & description)
  {
    return description;
  }

  static std::string msg_to_string(int errnum)
  {
    return ::strerror(errnum);
  }

  static std::string msg_to_string(std::system_error & err)
  {
    return err.what();
  }
};

/**
 * @brief Generic mavlink interface
 */
class MAVConnInterface
{
private:
  MAVConnInterface(const MAVConnInterface &) = delete;

public:
  using ReceivedCb = std::function<void (const mavlink::mavlink_message_t * message,
      const Framing framing)>;
  using ClosedCb = std::function<void (void)>;
  using PeerReceivedCb = std::function<void (PeerId peer,
      const mavlink::mavlink_message_t * message, const Framing framing)>;
  using PeerEventCb = std::function<void (PeerId peer, PeerEvent event)>;
  using Ptr = std::shared_ptr<MAVConnInterface>;
  using ConstPtr = std::shared_ptr<MAVConnInterface const>;
  using WeakPtr = std::weak_ptr<MAVConnInterface>;

  struct IOStat
  {
    size_t tx_total_bytes;     //!< total bytes transferred
    size_t rx_total_bytes;     //!< total bytes received
    float tx_speed;            //!< current transfer speed [B/s]
    float rx_speed;            //!< current receive speed [B/s]
    size_t tx_dropped_msgs;    //!< messages dropped from a full Tx queue
  };

  /**
   * @param[in] system_id     sysid for send_message
   * @param[in] component_id  compid for send_message
   */
  explicit MAVConnInterface(uint8_t system_id = 1, uint8_t component_id = MAV_COMP_ID_UDP_BRIDGE);

  /**
   * @brief Establish connection, automatically called by open_url()
   */
  virtual void connect(
    const ReceivedCb & cb_handle_message,
    const ClosedCb & cb_handle_closed_port = ClosedCb()) = 0;

  /**
   * @brief Close connection.
   */
  virtual void close() = 0;

  /**
   * @brief Send message (mavlink_message_t)
   *
   * Can be used to forward messages from other connection channel.
   *
   * @note Does not do finalization!
   *
   * A full Tx queue (MAX_TXQ_SIZE) drops the oldest message waiting, see IOStat.
   * @param[in] *message  not changed
   */
  virtual void send_message(const mavlink::mavlink_message_t * message) = 0;

  /**
   * @brief Send message (child of mavlink::Message)
   *
   * Does serialization inside.
   * System and Component ID = from this object.
   *
   * A full Tx queue (MAX_TXQ_SIZE) drops the oldest message waiting, see IOStat.
   * @param[in] &message  not changed
   */
  virtual void send_message(const mavlink::Message & message)
  {
    send_message(message, this->comp_id);
  }

  /**
   * @brief Send message (child of mavlink::Message)
   *
   * Does serialization inside.
   * System ID = from this object.
   * Component ID passed by argument.
   *
   * A full Tx queue (MAX_TXQ_SIZE) drops the oldest message waiting, see IOStat.
   * @param[in] &message  not changed
   * @param[in] src_compid  sets the component ID of the message source
   */
  virtual void send_message(const mavlink::Message & message, const uint8_t src_compid) = 0;

  /**
   * @brief Send message (mavlink_message_t) to one peer of the link
   *
   * PEER_ANY sends to every peer, the same as send_message(). A message for
   * a peer that does not exist (any more) is dropped.
   *
   * A full Tx queue (MAX_TXQ_SIZE) drops the oldest message waiting, see IOStat.
   */
  virtual void send_message_to(PeerId peer, const mavlink::mavlink_message_t * message)
  {
    (void)peer;
    send_message(message);
  }

  /**
   * @brief Forget a peer that was learned from incoming traffic.
   *
   * No effect on fixed peers. The peer is added again when it sends.
   */
  virtual void drop_peer(PeerId peer)
  {
    (void)peer;
  }

  //! Peers the link currently has.
  [[nodiscard]] virtual std::vector<PeerInfo> get_peers()
  {
    return {};
  }

  /**
   * @brief Send raw bytes (for some quirks)
   * A full Tx queue (MAX_TXQ_SIZE) drops the oldest message waiting, see IOStat.
   */
  virtual void send_bytes(const uint8_t * bytes, size_t length) = 0;

  /**
   * @brief Send message and ignore possible drop due to Tx queue limit
   */
  void send_message_ignore_drop(const mavlink::mavlink_message_t * message);

  /**
   * @brief Send message and ignore possible drop due to Tx queue limit
   *
   * System and Component ID = from this object.
   */
  void send_message_ignore_drop(const mavlink::Message & message)
  {
    send_message_ignore_drop(message, this->comp_id);
  }

  /**
   * @brief Send message and ignore possible drop due to Tx queue limit
   *
   * System ID = from this object.
   * Component ID passed by argument.
   */
  void send_message_ignore_drop(const mavlink::Message & message, const uint8_t src_compid);

  /**
   * @brief Send message to a peer and ignore possible drop due to Tx queue limit
   */
  void send_message_to_ignore_drop(PeerId peer, const mavlink::mavlink_message_t * message);

  //! Message receive callback
  ReceivedCb message_received_cb;
  //! Port closed notification callback
  ClosedCb port_closed_cb;
  /**
   * Message receive callback that also tells the peer. Called in addition to
   * message_received_cb. Set it before connect().
   */
  PeerReceivedCb peer_message_received_cb;
  /**
   * Peer appeared / gone notification. A peer is opened before its first
   * message is delivered. Set it before connect().
   */
  PeerEventCb peer_event_cb;

  [[nodiscard]] virtual mavlink::mavlink_status_t get_status();
  [[nodiscard]] virtual IOStat get_iostat();
  //! Link is in use: opened and not closed. It may be (re)connecting.
  [[nodiscard]] virtual bool is_open() = 0;
  //! Link can pass data right now.
  [[nodiscard]] virtual bool is_connected()
  {
    return is_open();
  }

  [[nodiscard]] inline uint8_t get_system_id()
  {
    return sys_id;
  }
  inline void set_system_id(uint8_t sysid)
  {
    sys_id = sysid;
  }
  [[nodiscard]] inline uint8_t get_component_id()
  {
    return comp_id;
  }
  inline void set_component_id(uint8_t compid)
  {
    comp_id = compid;
  }

  /**
   * Set protocol used for encoding mavlink::Mavlink messages.
   */
  void set_protocol_version(Protocol pver);
  [[nodiscard]] Protocol get_protocol_version();

  //! True when MAVLink v2 signing was configured on this link.
  [[nodiscard]] bool is_signing_enabled() const
  {
    return signing_enabled;
  }

  /**
   * @brief Enable MAVLink v2 packet signing for this connection.
   *
   * @param[in] secret_key         32-byte signing key
   * @param[in] sign_outgoing      enable signing for outgoing packets
   * @param[in] link_id            link id embedded in outgoing signatures
   * @param[in] initial_timestamp  optional initial timestamp in 10 usec units
   *                               since 2015-01-01 00:00:00 UTC.
   */
  void setup_signing(
    const std::array<uint8_t, 32> & secret_key,
    bool sign_outgoing = true,
    uint8_t link_id = 0,
    std::optional<uint64_t> initial_timestamp = std::nullopt);

  /**
   * @brief Disable MAVLink v2 packet signing.
   */
  void disable_signing();

  /**
   * @brief Configure callback for accepting unsigned packets while signing is enabled.
   */
  void set_accept_unsigned_callback(mavlink::mavlink_accept_unsigned_t cb);

  /**
   * @brief Construct connection from URL
   *
   * Supported URL schemas:
   * - serial://
   * - udp://
   * - tcp://
   * - tcp-l://
   * - ws://, wss:// (WebSocket client, plain and TLS)
   * - ws-l://, wss-l:// (WebSocket server, plain and TLS)
   *
   * Please see user's documentation for details.
   *
   * @param[in] url           resource locator
   * @param[in] system_id     optional system id
   * @param[in] component_id  optional component id
   * @param[in] shared_io     optional external io_context. If provided, caller owns
   *                          its execution/threading lifecycle.
   * @return @a Ptr to constructed interface class,
   *         or throw @a DeviceError if error occurred.
   */
  [[nodiscard]] static Ptr open_url(
    std::string url,
    uint8_t system_id = 1, uint8_t component_id = MAV_COMP_ID_UDP_BRIDGE,
    const ReceivedCb & cb_handle_message = ReceivedCb(),
    const ClosedCb & cb_handle_closed_port = ClosedCb(),
    asio::io_context * shared_io = nullptr
  );

  /**
   * @brief version of open_url() which do not perform connect()
   *
   * @param[in] shared_io        optional external io_context. If provided, caller owns
   *                             its execution/threading lifecycle.
   * @param[in] signing_defaults signing options used when the URL does not set
   *                             them; URL options override them field by field.
   */
  [[nodiscard]] static Ptr open_url_no_connect(
    std::string url,
    uint8_t system_id = 1,
    uint8_t component_id = MAV_COMP_ID_UDP_BRIDGE,
    asio::io_context * shared_io = nullptr,
    const SigningOptions & signing_defaults = SigningOptions());

  [[nodiscard]] static std::vector<std::string> get_known_dialects();

protected:
  uint8_t sys_id;    //!< Connection System Id
  uint8_t comp_id;   //!< Connection Component Id

  //! Maximum mavlink packet size + some extra bytes for padding.
  static constexpr size_t MAX_PACKET_SIZE = MAVLINK_MAX_PACKET_LEN + 16;
  //! Maximum count of messages waiting to be sent. The oldest is dropped for a new one.
  static constexpr size_t MAX_TXQ_SIZE = 1000;

  //! This map merge all dialect mavlink_msg_entry_t structs. Needed for packet parser.
  static std::unordered_map<mavlink::msgid_t, const mavlink::mavlink_msg_entry_t *> message_entries;

  //! Channel number used for logging.
  size_t conn_id;

  inline mavlink::mavlink_status_t * get_status_p()
  {
    return &m_tx_status;
  }

  //! Advance outgoing signing timestamp; call with the link Tx mutex held.
  void prepare_signing_send();

  inline mavlink::mavlink_message_t * get_buffer_p()
  {
    return &m_buffer;
  }

  /**
   * Parse buffer and emit massage_received.
   */
  void parse_buffer(const char * pfx, uint8_t * buf, const size_t bufsize, size_t bytes_received);

  /**
   * @brief Receive parser state of one byte stream.
   *
   * A link that receives from several peers (UDP) keeps one per peer, so that
   * a partial or malformed frame from one cannot corrupt frames of another.
   */
  struct RxParser
  {
    mavlink::mavlink_status_t status {};
    mavlink::mavlink_message_t buffer {};
  };

  /**
   * Called on the first valid frame of a buffer. May change the peer that
   * frame and the following ones are attributed to; return false to stop
   * parsing the buffer.
   */
  using FirstValidCb = std::function<bool (PeerId & peer)>;

  /**
   * Parse buffer with an externally kept parser state and emit message_received.
   *
   * @param[in] peer            peer the messages are attributed to
   * @param[in] on_first_valid  if set, called once for the first frame that
   *                            parses as Framing::ok, before it is emitted.
   *                            Returning false drops that frame and the rest
   *                            of the buffer.
   *
   * Does not account the bytes in iostat, the caller does.
   */
  void parse_buffer(
    RxParser & parser, PeerId peer, const char * pfx, const uint8_t * buf,
    size_t bytes_received, const FirstValidCb & on_first_valid = FirstValidCb());

  //! Forget a partially received frame, e.g. after a reconnect.
  void reset_rx_parser();

  void emit_message(PeerId peer, const mavlink::mavlink_message_t * message, Framing framing);
  void emit_peer_event(PeerId peer, PeerEvent event);

  void iostat_tx_add(size_t bytes);
  void iostat_rx_add(size_t bytes);
  //! Account a message dropped from a full Tx queue. Logs, but not each one.
  void iostat_tx_dropped(const char * pfx);

  void log_recv(const char * pfx, mavlink::mavlink_message_t & msg, Framing framing);
  void log_send(const char * pfx, const mavlink::mavlink_message_t * msg);
  void log_send_obj(const char * pfx, const mavlink::Message & msg);

private:
  friend const mavlink::mavlink_msg_entry_t * mavlink::mavlink_get_msg_entry(uint32_t msgid);
  friend class MAVConnTCPServer;

  static uint64_t default_signing_timestamp();
  void apply_signing_config(bool sign_outgoing, uint8_t link_id, uint64_t timestamp);
  void refresh_rx_signing_timestamp();
  void record_signing_rx_timestamp();
  //! Give an accepted client its own copy of this link's signing state.
  void copy_signing_to(MAVConnInterface & target) const;

  mavlink::mavlink_status_t m_rx_parse_status;
  mavlink::mavlink_message_t m_buffer;
  mavlink::mavlink_status_t m_rx_status;
  mavlink::mavlink_status_t m_tx_status;

  mavlink::mavlink_signing_t m_rx_signing;
  mavlink::mavlink_signing_t m_tx_signing;
  mavlink::mavlink_signing_streams_t m_rx_signing_streams;
  bool signing_enabled;
  std::atomic<uint64_t> m_rx_signing_timestamp_floor;

  std::atomic<size_t> tx_total_bytes, rx_total_bytes;
  std::atomic<size_t> tx_dropped_msgs;
  std::mutex iostat_mutex;
  size_t last_tx_total_bytes, last_rx_total_bytes;
  std::chrono::time_point<steady_clock> last_iostat;

  //! monotonic counter (increment only)
  static std::atomic<size_t> conn_id_counter;

  //! init_msg_entry() once flag
  static std::once_flag init_flag;

  /**
   * Initialize message_entries map
   *
   * autogenerated. placed in mavlink_helpers.cpp
   */
  static void init_msg_entry();
};

}  // namespace mavconn

#endif  // MAVCONN__INTERFACE_HPP_
