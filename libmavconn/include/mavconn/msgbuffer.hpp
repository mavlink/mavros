//
// libmavconn
// Copyright 2014,2015,2016,2021 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//
/**
 * @brief MAVConn message buffer class (internal)
 * @file msgbuffer.h
 * @author Vladimir Ermakov <vooon341@gmail.com>
 *
 * @addtogroup mavconn
 * @{
 */

#pragma once
#ifndef MAVCONN__MSGBUFFER_HPP_
#define MAVCONN__MSGBUFFER_HPP_

#include <cassert>
#include <stdexcept>

#include <mavconn/mavlink_dialect.hpp>

namespace mavconn
{

/**
 * @brief Message buffer for internal use in libmavconn
 */
struct MsgBuffer
{
  //! Maximum buffer size with padding for CRC bytes (280 + padding)
  static constexpr ssize_t MAX_SIZE = MAVLINK_MAX_PACKET_LEN + 16;
  uint8_t data[MAX_SIZE];
  ssize_t len;
  ssize_t pos;

  MsgBuffer()
  : data{},
    len(0),
    pos(0)
  {
  }

  /**
   * @brief Buffer constructor from mavlink_message_t
   */
  explicit MsgBuffer(const mavlink::mavlink_message_t * msg)
  : pos(0)
  {
    len = mavlink::mavlink_msg_to_send_buffer(data, msg);
    // paranoic check, it must be less than MAVLINK_MAX_PACKET_LEN
    assert(len < MAX_SIZE);
  }

  /**
   * @brief Buffer constructor from mavlink_message_t with signing state.
   *
   * Without outgoing signing the frame is copied as is, including a bad CRC
   * or unknown message id. With outgoing signing the frame is finalized
   * again so its header flags, CRC and signature match this link.
   */
  MsgBuffer(const mavlink::mavlink_message_t * msg, mavlink::mavlink_status_t * status)
  : pos(0)
  {
    const bool signing = status && status->signing &&
      (status->signing->flags & MAVLINK_SIGNING_FLAG_SIGN_OUTGOING);
    if (!signing) {
      len = mavlink::mavlink_msg_to_send_buffer(data, msg);
    } else {
      const auto * entry = mavlink::mavlink_get_msg_entry(msg->msgid);
      if (!entry) {
        // Unknown ids cannot be finalized or signed; never send them unsigned.
        throw std::length_error("cannot sign unknown message id");
      }

      mavlink::mavlink_message_t out = *msg;
      mavlink::mavlink_status_t tx_status = *status;
      tx_status.current_tx_seq = out.seq;
#ifdef MAVLINK_IFLAG_TARGET32
      const uint32_t target_sysid =
        (out.incompat_flags & MAVLINK_IFLAG_TARGET32) ? out.target_sysid : 0;
      mavlink::mavlink_finalize_message_buffer_target(
        &out, out.sysid, out.compid, &tx_status,
        entry->min_msg_len, out.len, entry->crc_extra, target_sysid);
#else
      mavlink::mavlink_finalize_message_buffer(
        &out, out.sysid, out.compid, &tx_status,
        entry->min_msg_len, out.len, entry->crc_extra);
#endif
      len = mavlink::mavlink_msg_to_send_buffer(data, &out);
    }
    // paranoic check, it must be less than MAVLINK_MAX_PACKET_LEN
    assert(len < MAX_SIZE);
  }

  /**
   * @brief Buffer constructor for mavlink::Message derived object.
   */
  MsgBuffer(
    const mavlink::Message & obj, mavlink::mavlink_status_t * status, uint8_t sysid,
    uint8_t compid)
  : pos(0)
  {
    mavlink::mavlink_message_t msg;
    mavlink::MsgMap map(msg);

    auto mi = obj.get_message_info();

    obj.serialize(map);
    mavlink::mavlink_finalize_message_buffer(
      &msg, sysid, compid, status, mi.min_length, mi.length,
      mi.crc_extra);

    len = mavlink::mavlink_msg_to_send_buffer(data, &msg);
    // paranoic check, it must be less than MAVLINK_MAX_PACKET_LEN
    assert(len < MAX_SIZE);
  }

  /**
   * @brief Buffer constructor for send_bytes()
   * @param[in] nbytes should be less than MAX_SIZE
   */
  MsgBuffer(const uint8_t * bytes, ssize_t nbytes)
  : len(nbytes),
    pos(0)
  {
    assert(0 < nbytes && nbytes < MAX_SIZE);
    std::memcpy(data, bytes, nbytes);
  }

  virtual ~MsgBuffer()
  {
    pos = 0;
    len = 0;
  }

  uint8_t * dpos()
  {
    return data + pos;
  }

  ssize_t nbytes()
  {
    return len - pos;
  }
};

}  // namespace mavconn

#endif  // MAVCONN__MSGBUFFER_HPP_
