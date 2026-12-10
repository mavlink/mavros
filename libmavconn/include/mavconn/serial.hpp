//
// libmavconn
// Copyright 2013,2014,2015,2016,2021 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//
/**
 * @brief MAVConn Serial link class
 * @file serial.h
 * @author Vladimir Ermakov <vooon341@gmail.com>
 *
 * @addtogroup mavconn
 * @{
 */

#pragma once
#ifndef MAVCONN__SERIAL_HPP_
#define MAVCONN__SERIAL_HPP_

#include <atomic>
#include <deque>
#include <memory>
#include <string>

#include <asio.hpp>
#include <mavconn/interface.hpp>
#include <mavconn/io_context_runner.hpp>
#include <mavconn/msgbuffer.hpp>

namespace mavconn
{

/**
 * @brief Serial interface
 */
class MAVConnSerial : public MAVConnInterface,
  public std::enable_shared_from_this<MAVConnSerial>
{
public:
  static constexpr auto DEFAULT_DEVICE = "/dev/ttyACM0";
  static constexpr auto DEFAULT_BAUDRATE = 57600;

  /**
   * Open and run serial link.
   *
   * @param[in] device    TTY device path
   * @param[in] baudrate  serial baudrate
   * @param[in] shared_io optional external io_context. If provided, caller owns
   *                      its execution/threading lifecycle.
   */
  MAVConnSerial(
    uint8_t system_id = 1, uint8_t component_id = MAV_COMP_ID_UDP_BRIDGE,
    std::string device = DEFAULT_DEVICE, unsigned baudrate = DEFAULT_BAUDRATE,
    bool hwflow = false, asio::io_context * shared_io = nullptr);
  virtual ~MAVConnSerial();

  void connect(
    const ReceivedCb & cb_handle_message,
    const ClosedCb & cb_handle_closed_port = ClosedCb()) override;
  void close() override;

  void send_message(const mavlink::mavlink_message_t * message) override;
  void send_message(const mavlink::Message & message, const uint8_t source_compid) override;
  void send_bytes(const uint8_t * bytes, size_t length) override;

  [[nodiscard]] inline bool is_open() override
  {
    return serial_dev.is_open();
  }

private:
  IoContextRunner io_runner;
  asio::io_context & io_context;
  asio::serial_port serial_dev;

  std::atomic<bool> tx_in_progress;
  std::deque<MsgBuffer> tx_q;   //!< messages waiting
  MsgBuffer tx_buf;             //!< the message being written
  std::array<uint8_t, MsgBuffer::MAX_SIZE> rx_buf;
  std::mutex mutex;

  void do_read();
  void do_write(bool check_tx_state);
  //! Makes room for one more message in tx_q. Call with mutex held.
  void drop_oldest_if_full();
};

}  // namespace mavconn

#endif  // MAVCONN__SERIAL_HPP_
