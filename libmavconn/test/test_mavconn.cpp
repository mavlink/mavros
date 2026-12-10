//
// libmavconn
// Copyright 2013-2016,2018,2021 Vladimir Ermakov, All rights reserved.
//
// This file is part of the mavros package and subject to the license terms
// in the top-level LICENSE file of the mavros repository.
// https://github.com/mavlink/mavros/tree/master/LICENSE.md
//

/**
 * Test mavconn library
 */

// Gmock broken on Ubuntu (thrusty),
//  its gmock 1.6 require gtest 1.7, while repository only provides 1.6
//  this error exist one year without any updates.
//  https://bugs.launchpad.net/ubuntu/+source/google-mock/+bug/1201279
//
//  I think on Debian that was fixed while ago. But i can't use it in ros buildfarm.
// #include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "mavconn/interface.hpp"
#include "mavconn/serial.hpp"
#include "mavconn/tcp.hpp"
#include "mavconn/thread_utils.hpp"
#include "mavconn/udp.hpp"

using namespace mavconn; // NOLINT
using mavlink_message_t = mavlink::mavlink_message_t;
using msgid_t = mavlink::msgid_t;

namespace mavlink
{
namespace common
{
using namespace mavlink::minimal;     // NOLINT
namespace msg
{
using namespace mavlink::minimal::msg;         // NOLINT
}
}
}  // namespace mavlink

static void send_heartbeat(MAVConnInterface * ip)
{
  using mavlink::common::MAV_AUTOPILOT;
  using mavlink::common::MAV_MODE;
  using mavlink::common::MAV_STATE;
  using mavlink::common::MAV_TYPE;

  mavlink::common::msg::HEARTBEAT hb = {};
  hb.type = static_cast<int>(MAV_TYPE::ONBOARD_CONTROLLER);
  hb.autopilot = static_cast<int>(MAV_AUTOPILOT::INVALID);
  hb.base_mode = static_cast<int>(MAV_MODE::MANUAL_ARMED);
  hb.custom_mode = 0;
  hb.system_status = static_cast<int>(MAV_STATE::ACTIVE);

  ip->send_message(hb);
}

class DummyConn : public MAVConnInterface
{
public:
  using MAVConnInterface::iostat_rx_add;
  using MAVConnInterface::iostat_tx_add;

  void connect(
    const ReceivedCb & cb_handle_message [[maybe_unused]],
    const ClosedCb & cb_handle_closed_port [[maybe_unused]] = ClosedCb()) override
  {}

  void close() override {}

  void send_message(const mavlink_message_t * message [[maybe_unused]]) override {}

  void send_message(
    const mavlink::Message & message [[maybe_unused]],
    const uint8_t source_compid [[maybe_unused]]) override
  {}

  void send_bytes(
    const uint8_t * bytes [[maybe_unused]],
    size_t length [[maybe_unused]]) override
  {}

  bool is_open() override
  {
    return true;
  }
};

TEST(UTILS, format)
{
  using mavconn::utils::format;

  EXPECT_EQ("ep:1000", format("ep:%d", 1000));
  EXPECT_EQ("hello world", format("hello %s", "world"));
  EXPECT_EQ("a/b", format("%s/%s", "a", "b"));
  EXPECT_EQ("", format(""));
  EXPECT_EQ("", format("%s", ""));
  EXPECT_EQ("123456", format("%zu", size_t(123456)));
  EXPECT_EQ("AB", format("%2X", 0xAB));

  // larger than the format() stack buffer (256 bytes); must grow correctly
  const std::string big(500, 'x');
  EXPECT_EQ("big:" + big, format("big:%s", big.c_str()));

  // boundary: 255 chars fit in the stack buffer, 256 must grow
  const std::string s255(255, 'a');
  EXPECT_EQ(s255, format("%s", s255.c_str()));
  const std::string s256(256, 'b');
  EXPECT_EQ(s256, format("%s", s256.c_str()));
}

#ifdef __linux__
TEST(UTILS, set_this_thread_sched_fifo)
{
  using mavconn::utils::set_this_thread_sched_fifo;

  std::thread(
    []() {
      EXPECT_EQ(EINVAL, set_this_thread_sched_fifo(1000));

      // Either applied, or refused without CAP_SYS_NICE / rtprio limit.
      int ret = set_this_thread_sched_fifo(1);
      int policy = -1;
      sched_param sp{};
      ASSERT_EQ(0, pthread_getschedparam(pthread_self(), &policy, &sp));
      if (ret == 0) {
        EXPECT_EQ(SCHED_FIFO, policy);
        EXPECT_EQ(1, sp.sched_priority);
      } else {
        EXPECT_EQ(EPERM, ret);
        EXPECT_EQ(SCHED_OTHER, policy);
      }
    }).join();
}
#endif

TEST(IOSTAT, finite_speed_for_subsecond_polling)
{
  DummyConn conn;
  conn.iostat_tx_add(64);
  conn.iostat_rx_add(128);

  const auto stat = conn.get_iostat();
  EXPECT_EQ(stat.tx_total_bytes, 64U);
  EXPECT_EQ(stat.rx_total_bytes, 128U);
  EXPECT_TRUE(std::isfinite(stat.tx_speed));
  EXPECT_TRUE(std::isfinite(stat.rx_speed));
}

class UDP : public ::testing::Test
{
public:
  std::mutex mutex;
  std::condition_variable cond;

  msgid_t message_id;

  void recv_message(const mavlink_message_t * message, const Framing framing [[maybe_unused]])
  {
    // printf("Got message %u, len: %u, framing: %d\n", message->msgid, message->len, int(framing));
    std::lock_guard<std::mutex> lock(mutex);
    message_id = message->msgid;
    cond.notify_one();
  }

  bool wait_one()
  {
    std::unique_lock<std::mutex> lock(mutex);
    return cond.wait_for(lock, std::chrono::seconds(2)) == std::cv_status::no_timeout;
  }
};

#if 0
// XXX(vooon): temporary disable that check - it don't work on Travis (with ICI)
TEST_F(UDP, bind_error)
{
  MAVConnInterface::Ptr conns[2];

  conns[0] = std::make_shared<MAVConnUDP>(42, 200, "localhost", 45000);
  ASSERT_THROW(conns[1] = std::make_shared<MAVConnUDP>(42, 200, "localhost", 45000), DeviceError);
}
#endif

TEST_F(UDP, send_message)
{
  MAVConnInterface::Ptr echo, client;

  message_id = std::numeric_limits<msgid_t>::max();
  auto msgid = mavlink::common::msg::HEARTBEAT::MSG_ID;

  // create echo server
  echo = std::make_shared<MAVConnUDP>(42, 200, "0.0.0.0", 45002);
  echo->connect(
    [&](const mavlink_message_t * msg, const Framing framing [[maybe_unused]]) {
      echo->send_message(msg);
    });

  // create client
  client = std::make_shared<MAVConnUDP>(44, 200, "0.0.0.0", 45003, "localhost", 45002);
  client->connect(
    [this](const mavlink_message_t * msg, const Framing framing) {
      this->recv_message(msg, framing);
    });

  // wait echo
  send_heartbeat(client.get());
  send_heartbeat(client.get());
  EXPECT_TRUE(wait_one());
  EXPECT_EQ(message_id, msgid);
}

TEST(IO_THREAD, udp_shared_io_context_stays_running_after_close)
{
  asio::io_context shared_io;
  auto io_work =
    std::make_unique<asio::executor_work_guard<asio::io_context::executor_type>>(
    asio::make_work_guard(shared_io));
  std::jthread io_thread([&shared_io]() {shared_io.run();});

  std::mutex mutex;
  std::condition_variable cond;
  bool got_echo = false;
  bool posted_done = false;

  auto echo = std::make_shared<MAVConnUDP>(
    42, 200, "0.0.0.0", 45022, "", MAVConnUDP::DEFAULT_REMOTE_PORT, &shared_io);
  echo->connect(
    [&](const mavlink_message_t * msg, const Framing framing [[maybe_unused]]) {
      echo->send_message(msg);
    });

  auto client = std::make_shared<MAVConnUDP>(
    44, 200, "0.0.0.0", 45023, "localhost", 45022, &shared_io);
  client->connect(
    [&](const mavlink_message_t * message [[maybe_unused]],
    const Framing framing [[maybe_unused]])
    {
      std::lock_guard<std::mutex> lock(mutex);
      got_echo = true;
      cond.notify_all();
    });

  send_heartbeat(client.get());
  send_heartbeat(client.get());
  {
    std::unique_lock<std::mutex> lock(mutex);
    EXPECT_TRUE(cond.wait_for(lock, std::chrono::seconds(2), [&]() {return got_echo;}));
  }

  echo->close();

  asio::post(shared_io, [&]() {
      std::lock_guard<std::mutex> lock(mutex);
      posted_done = true;
      cond.notify_all();
  });
  {
    std::unique_lock<std::mutex> lock(mutex);
    EXPECT_TRUE(cond.wait_for(lock, std::chrono::seconds(2), [&]() {return posted_done;}));
  }

  client->close();
  io_work.reset();
  shared_io.stop();
}

TEST(IO_THREAD, udp_close_from_callback_does_not_deadlock)
{
  std::mutex mutex;
  std::condition_variable cond;
  bool callback_finished = false;
  bool closed_callback_called = false;

  auto echo = std::make_shared<MAVConnUDP>(42, 200, "0.0.0.0", 45032);
  echo->connect(
    [&](const mavlink_message_t * msg, const Framing framing [[maybe_unused]]) {
      echo->send_message(msg);
    });

  auto client = std::make_shared<MAVConnUDP>(
    44, 200, "0.0.0.0", 45033, "localhost", 45032);
  client->connect(
    [&](const mavlink_message_t * message [[maybe_unused]],
    const Framing framing [[maybe_unused]])
    {
      client->close();
      std::lock_guard<std::mutex> lock(mutex);
      callback_finished = true;
      cond.notify_all();
    },
    [&]() {
      std::lock_guard<std::mutex> lock(mutex);
      closed_callback_called = true;
      cond.notify_all();
    });

  send_heartbeat(client.get());
  send_heartbeat(client.get());

  {
    std::unique_lock<std::mutex> lock(mutex);
    EXPECT_EQ(
      cond.wait_for(lock, std::chrono::seconds(2), [&]() {return callback_finished;}), true);
    EXPECT_EQ(
      cond.wait_for(lock, std::chrono::seconds(2), [&]() {return closed_callback_called;}), true);
  }

  echo->close();
}

//! Serialized HEARTBEAT frame, as a peer that is not a MAVConn link would send it.
static std::vector<uint8_t> heartbeat_frame(uint8_t sysid = 55)
{
  mavlink::common::msg::HEARTBEAT hb = {};
  mavlink::mavlink_message_t msg;
  mavlink::MsgMap map(msg);
  mavlink::mavlink_status_t status {};

  auto mi = hb.get_message_info();
  hb.serialize(map);
  mavlink::mavlink_finalize_message_buffer(
    &msg, sysid, 1, &status, mi.min_length, mi.length, mi.crc_extra);

  std::vector<uint8_t> buf(MAVLINK_MAX_PACKET_LEN);
  buf.resize(mavlink::mavlink_msg_to_send_buffer(buf.data(), &msg));
  return buf;
}

static bool wait_until(
  const std::function<bool()> & pred,
  std::chrono::milliseconds timeout = std::chrono::seconds(2))
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!pred()) {
    if (std::chrono::steady_clock::now() > deadline) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return true;
}

//! Plain UDP socket on loopback, to send whatever bytes a test needs.
class RawUDP
{
public:
  RawUDP()
  : socket(io, asio::ip::udp::endpoint(asio::ip::address_v4::loopback(), 0))
  {}

  void send_to(uint16_t port, const std::vector<uint8_t> & data)
  {
    socket.send_to(
      asio::buffer(data),
      asio::ip::udp::endpoint(asio::ip::address_v4::loopback(), port));
  }

  //! Number of datagrams waiting in the socket.
  size_t received()
  {
    size_t count = 0;
    std::array<uint8_t, 2048> buf;
    asio::ip::udp::endpoint from;
    asio::error_code ec;

    socket.non_blocking(true);
    while (socket.receive_from(asio::buffer(buf), from, 0, ec) > 0 && !ec) {
      count++;
    }
    return count;
  }

  std::string endpoint()
  {
    return "127.0.0.1:" + std::to_string(socket.local_endpoint().port());
  }

private:
  asio::io_context io;
  asio::ip::udp::socket socket;
};

// A new sender is added next to the remotes already known. It used to replace
// them: one datagram from anywhere redirected all outgoing traffic.
TEST(UDP_REMOTES, second_sender_does_not_replace_first)
{
  std::atomic<int> server_rx {0}, first_rx {0}, second_rx {0};

  auto server = std::make_shared<MAVConnUDP>(42, 200, "0.0.0.0", 45050);
  server->connect([&](const mavlink_message_t *, const Framing) {server_rx++;});

  auto first = std::make_shared<MAVConnUDP>(44, 200, "0.0.0.0", 45051, "localhost", 45050);
  first->connect([&](const mavlink_message_t *, const Framing) {first_rx++;});
  auto second = std::make_shared<MAVConnUDP>(45, 200, "0.0.0.0", 45052, "localhost", 45050);
  second->connect([&](const mavlink_message_t *, const Framing) {second_rx++;});

  send_heartbeat(first.get());
  ASSERT_TRUE(wait_until([&]() {return server_rx >= 1;}));
  send_heartbeat(second.get());
  ASSERT_TRUE(wait_until([&]() {return server_rx >= 2;}));

  EXPECT_EQ(server->get_remote_endpoints().size(), 2u);

  send_heartbeat(server.get());
  EXPECT_TRUE(wait_until([&]() {return first_rx >= 1 && second_rx >= 1;}));

  server->close();
  first->close();
  second->close();
}

// Bytes that are not a valid frame do not make the sender a destination, and
// do not disturb the remote given in the URL.
TEST(UDP_REMOTES, junk_does_not_add_remote)
{
  std::atomic<int> server_rx {0}, server_bad {0}, peer_rx {0};

  auto server = std::make_shared<MAVConnUDP>(42, 200, "0.0.0.0", 45053, "localhost", 45054);
  server->connect(
    [&](const mavlink_message_t *, const Framing framing) {
      if (framing == Framing::ok) {
        server_rx++;
      } else {
        server_bad++;
      }
    });
  auto peer = std::make_shared<MAVConnUDP>(44, 200, "0.0.0.0", 45054, "localhost", 45053);
  peer->connect([&](const mavlink_message_t *, const Framing) {peer_rx++;});

  RawUDP stranger;
  auto bad_crc = heartbeat_frame();
  bad_crc[bad_crc.size() - 1] ^= 0xff;

  stranger.send_to(45053, {0x00});
  stranger.send_to(45053, std::vector<uint8_t>(50, 0xa5));
  stranger.send_to(45053, bad_crc);

  // The stranger's datagrams are processed before the peer's one that follows.
  send_heartbeat(peer.get());
  ASSERT_TRUE(wait_until([&]() {return server_rx >= 1;}));
  EXPECT_EQ(server_rx, 1);
  // the frame with a broken checksum is still reported, marked as such
  EXPECT_EQ(server_bad, 1);

  auto remotes = server->get_remote_endpoints();
  ASSERT_EQ(remotes.size(), 1u);
  EXPECT_EQ(remotes[0], "127.0.0.1:45054");

  send_heartbeat(server.get());
  EXPECT_TRUE(wait_until([&]() {return peer_rx >= 1;}));
  EXPECT_EQ(stranger.received(), 0u);

  // A valid frame is what it takes to be added.
  stranger.send_to(45053, heartbeat_frame());
  ASSERT_TRUE(wait_until([&]() {return server_rx >= 2;}));
  remotes = server->get_remote_endpoints();
  ASSERT_EQ(remotes.size(), 2u);
  EXPECT_EQ(remotes[1], stranger.endpoint());

  send_heartbeat(server.get());
  EXPECT_TRUE(wait_until([&]() {return stranger.received() >= 1;}));
  EXPECT_TRUE(wait_until([&]() {return peer_rx >= 2;}));

  server->close();
  peer->close();
}

// Peers may pack several frames into one datagram. The receive buffer used to
// hold one frame only, the rest of the datagram was lost.
TEST(UDP_REMOTES, datagram_with_many_frames)
{
  std::atomic<int> server_rx {0};

  auto server = std::make_shared<MAVConnUDP>(42, 200, "0.0.0.0", 45055);
  server->connect(
    [&](const mavlink_message_t *, const Framing framing) {
      if (framing == Framing::ok) {
        server_rx++;
      }
    });

  const auto frame = heartbeat_frame();
  std::vector<uint8_t> datagram;
  for (int i = 0; i < 40; i++) {
    datagram.insert(datagram.end(), frame.begin(), frame.end());
  }
  ASSERT_GT(datagram.size(), 512u);

  RawUDP sender;
  sender.send_to(45055, datagram);

  EXPECT_TRUE(wait_until([&]() {return server_rx >= 40;}));
  EXPECT_EQ(server_rx, 40);

  server->close();
}

// The number of learned remotes is bounded, and talking peers are not evicted.
TEST(UDP_REMOTES, remote_table_is_bounded)
{
  std::atomic<int> server_rx {0};

  auto server = std::make_shared<MAVConnUDP>(42, 200, "0.0.0.0", 45056);
  server->connect([&](const mavlink_message_t *, const Framing) {server_rx++;});

  const int limit = MAVConnUDP::MAX_REMOTES;
  std::vector<std::unique_ptr<RawUDP>> senders;
  for (int i = 0; i < limit + 4; i++) {
    senders.push_back(std::make_unique<RawUDP>());
    senders.back()->send_to(45056, heartbeat_frame(100 + i));
    // keep the order: the first ones in are the ones that stay
    ASSERT_TRUE(wait_until([&]() {return server_rx >= std::min(i + 1, limit);}));
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(server_rx, limit);
  EXPECT_EQ(server->get_remote_endpoints().size(), static_cast<size_t>(limit));

  send_heartbeat(server.get());
  EXPECT_TRUE(wait_until([&]() {return senders.front()->received() >= 1;}));
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(senders.back()->received(), 0u);

  server->close();
}

class TCP : public UDP
{
};

static bool accept_unsigned_for_test(
  const mavlink::mavlink_status_t * status [[maybe_unused]],
  uint32_t msgid [[maybe_unused]])
{
  return true;
}

TEST_F(TCP, bind_error)
{
  MAVConnInterface::Ptr conns[2];

  conns[0] = std::make_shared<MAVConnTCPServer>(42, 200, "localhost", 57600);
  conns[0]->connect(MAVConnInterface::ReceivedCb());
  ASSERT_THROW(
    conns[1] = std::make_shared<MAVConnTCPServer>(
      42, 200, "localhost",
      57600), DeviceError);
  conns[0]->close();
}

TEST_F(TCP, connect_error)
{
  MAVConnInterface::Ptr client;
  ASSERT_THROW(
    client = std::make_shared<MAVConnTCPClient>(42, 200, "localhost", 57666),
    DeviceError);
}

TEST_F(TCP, send_message)
{
  MAVConnInterface::Ptr echo_server, client;

  message_id = std::numeric_limits<msgid_t>::max();
  auto msgid = mavlink::common::msg::HEARTBEAT::MSG_ID;

  // create echo server
  echo_server = std::make_shared<MAVConnTCPServer>(42, 200, "0.0.0.0", 57602);
  echo_server->connect(
    [&](const mavlink_message_t * msg, const Framing framing [[maybe_unused]]) {
      echo_server->send_message(msg);
    });

  // create client
  client = std::make_shared<MAVConnTCPClient>(44, 200, "localhost", 57602);
  client->connect(
    [this](const mavlink_message_t * msg, const Framing framing) {
      this->recv_message(msg, framing);
    });

  // wait echo
  send_heartbeat(client.get());
  send_heartbeat(client.get());
  EXPECT_TRUE(wait_one());
  EXPECT_EQ(message_id, msgid);

  client->close();
  echo_server->close();
}

TEST_F(TCP, client_reconnect)
{
  MAVConnInterface::Ptr echo_server;
  MAVConnInterface::Ptr client1, client2;

  // create echo server
  echo_server = std::make_shared<MAVConnTCPServer>(42, 200, "0.0.0.0", 57604);
  echo_server->connect(
    [&](const mavlink_message_t * msg, const Framing framing [[maybe_unused]]) {
      echo_server->send_message(msg);
    });

  EXPECT_NO_THROW(
  {
    client1 = std::make_shared<MAVConnTCPClient>(44, 200, "localhost", 57604);
  });

  EXPECT_NO_THROW(
  {
    client2 = std::make_shared<MAVConnTCPClient>(45, 200, "localhost", 57604);
  });

  EXPECT_NO_THROW(
  {
    if (client1) {
      client1->close();
    }
    client1 = std::make_shared<MAVConnTCPClient>(46, 200, "localhost", 57604);
  });

  if (client1) {
    client1->close();
  }
  if (client2) {
    client2->close();
  }
  echo_server->close();
}

TEST(SERIAL, open_error)
{
  MAVConnInterface::Ptr serial;
  ASSERT_THROW(
    serial = std::make_shared<MAVConnSerial>(
      42, 200, "/some/magic/not/exist/path",
      57600),
    DeviceError);
}

TEST(SIGNING, udp_signed_packet_is_accepted)
{
  std::mutex mutex;
  std::condition_variable cond;
  auto got = false;
  auto framing = Framing::incomplete;
  auto message_id = std::numeric_limits<msgid_t>::max();

  const std::array<uint8_t, 32> key {0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42,
    0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42, 0x42,
    0x42, 0x42, 0x42, 0x42, 0x42, 0x42};

  auto receiver = std::make_shared<MAVConnUDP>(42, 200, "0.0.0.0", 45042);
  receiver->setup_signing(key, true, 1, 1U);
  receiver->connect(
    [&](const mavlink_message_t * message, const Framing msg_framing) {
      std::lock_guard<std::mutex> lock(mutex);
      message_id = message->msgid;
      framing = msg_framing;
      got = true;
      cond.notify_all();
    });

  auto sender = std::make_shared<MAVConnUDP>(44, 200, "0.0.0.0", 45043, "localhost", 45042);
  sender->setup_signing(key, true, 2, 1U);
  sender->connect(MAVConnInterface::ReceivedCb());

  send_heartbeat(sender.get());
  send_heartbeat(sender.get());

  {
    std::unique_lock<std::mutex> lock(mutex);
    EXPECT_TRUE(cond.wait_for(lock, std::chrono::seconds(2), [&]() {return got;}));
  }
  EXPECT_EQ(framing, Framing::ok);
  EXPECT_EQ(message_id, mavlink::common::msg::HEARTBEAT::MSG_ID);

  sender->close();
  receiver->close();
}

TEST(SIGNING, udp_signature_mismatch_is_reported)
{
  std::mutex mutex;
  std::condition_variable cond;
  auto got = false;
  auto framing = Framing::incomplete;

  const std::array<uint8_t, 32> sender_key {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
    0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
    0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11};
  const std::array<uint8_t, 32> receiver_key {0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22,
    0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22,
    0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22};

  auto receiver = std::make_shared<MAVConnUDP>(42, 200, "0.0.0.0", 45044);
  receiver->setup_signing(receiver_key, true, 1, 1U);
  receiver->connect(
    [&](const mavlink_message_t * message [[maybe_unused]], const Framing msg_framing) {
      std::lock_guard<std::mutex> lock(mutex);
      framing = msg_framing;
      got = true;
      cond.notify_all();
    });

  auto sender = std::make_shared<MAVConnUDP>(44, 200, "0.0.0.0", 45045, "localhost", 45044);
  sender->setup_signing(sender_key, true, 2, 1U);
  sender->connect(MAVConnInterface::ReceivedCb());

  send_heartbeat(sender.get());
  send_heartbeat(sender.get());

  {
    std::unique_lock<std::mutex> lock(mutex);
    EXPECT_TRUE(cond.wait_for(lock, std::chrono::seconds(2), [&]() {return got;}));
  }
  EXPECT_EQ(framing, Framing::bad_signature);

  sender->close();
  receiver->close();
}

// With signing set up, only a sender that signs with our key is learned.
TEST(SIGNING, udp_unknown_sender_with_wrong_key_is_not_learned)
{
  std::atomic<int> received {0}, rejected {0};

  const std::array<uint8_t, 32> sender_key {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
    0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11,
    0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x11};
  const std::array<uint8_t, 32> receiver_key {0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22,
    0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22,
    0x22, 0x22, 0x22, 0x22, 0x22, 0x22, 0x22};

  auto receiver = std::make_shared<MAVConnUDP>(42, 200, "0.0.0.0", 45048);
  receiver->setup_signing(receiver_key, true, 1, 1U);
  receiver->connect(
    [&](const mavlink_message_t *, const Framing framing) {
      if (framing == Framing::ok) {
        received++;
      } else {
        rejected++;
      }
    });

  auto wrong = std::make_shared<MAVConnUDP>(44, 200, "0.0.0.0", 45049, "localhost", 45048);
  wrong->setup_signing(sender_key, true, 2, 1U);
  wrong->connect(MAVConnInterface::ReceivedCb());

  send_heartbeat(wrong.get());
  send_heartbeat(wrong.get());

  // The frames are reported as rejected, but their sender gets nothing back.
  EXPECT_TRUE(wait_until([&]() {return rejected >= 2;}));
  EXPECT_EQ(received, 0);
  EXPECT_TRUE(receiver->get_remote_endpoints().empty());

  auto right = std::make_shared<MAVConnUDP>(45, 200, "0.0.0.0", 45057, "localhost", 45048);
  right->setup_signing(receiver_key, true, 3, 1U);
  right->connect(MAVConnInterface::ReceivedCb());

  send_heartbeat(right.get());
  EXPECT_TRUE(wait_until([&]() {return received >= 1;}));

  const auto remotes = receiver->get_remote_endpoints();
  ASSERT_EQ(remotes.size(), 1u);
  EXPECT_EQ(remotes[0], "127.0.0.1:45057");

  wrong->close();
  right->close();
  receiver->close();
}

TEST(SIGNING, udp_accept_unsigned_callback_allows_unsigned_packets)
{
  std::mutex mutex;
  std::condition_variable cond;
  auto got = false;
  auto framing = Framing::incomplete;
  auto message_id = std::numeric_limits<msgid_t>::max();

  const std::array<uint8_t, 32> receiver_key {0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33,
    0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33,
    0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33};

  auto receiver = std::make_shared<MAVConnUDP>(42, 200, "0.0.0.0", 45046);
  receiver->setup_signing(receiver_key, true, 1, 1U);
  receiver->set_accept_unsigned_callback(accept_unsigned_for_test);
  receiver->connect(
    [&](const mavlink_message_t * message, const Framing msg_framing) {
      std::lock_guard<std::mutex> lock(mutex);
      message_id = message->msgid;
      framing = msg_framing;
      got = true;
      cond.notify_all();
    });

  auto sender = std::make_shared<MAVConnUDP>(44, 200, "0.0.0.0", 45047, "localhost", 45046);
  sender->connect(MAVConnInterface::ReceivedCb());

  send_heartbeat(sender.get());
  send_heartbeat(sender.get());

  {
    std::unique_lock<std::mutex> lock(mutex);
    EXPECT_TRUE(cond.wait_for(lock, std::chrono::seconds(2), [&]() {return got;}));
  }
  EXPECT_EQ(framing, Framing::ok);
  EXPECT_EQ(message_id, mavlink::common::msg::HEARTBEAT::MSG_ID);

  sender->close();
  receiver->close();
}

#if 0
TEST(URL, open_url_serial)
{
  MAVConnInterface::Ptr serial;
  MAVConnSerial * serial_p;

  /* not best way to test tty access,
   * but it does not require any preparation
   * Disabled because it breaks terminal.
   */
  EXPECT_NO_THROW(
  {
    serial = MAVConnInterface::open_url("/dev/tty:115200");
    serial_p = dynamic_cast<MAVConnSerial *>(serial.get());
    EXPECT_NE(serial_p, nullptr);
  });

  EXPECT_NO_THROW(
  {
    serial = MAVConnInterface::open_url("serial:///dev/tty:115200?ids=2,240");
    serial_p = dynamic_cast<MAVConnSerial *>(serial.get());
    EXPECT_NE(serial_p, nullptr);
  });
}
#endif

TEST(URL, open_url_serial_baudrate)
{
  // regression test for #2265: baudrate must not be limited to uint16.
  // A parse error is reported as "DeviceError:url:..." while a device open
  // failure (device path missing) is reported as "DeviceError:serial:...".
  {
    // Valid baudrate above uint16 max must pass parsing (reach device open).
    try {
      [[maybe_unused]] auto p =
        MAVConnInterface::open_url_no_connect("serial:///non-existent-mavros-test:921600");
      ADD_FAILURE() << "expected DeviceError from device open";
    } catch (const DeviceError & e) {
      const std::string msg = e.what();
      EXPECT_NE(msg.find("DeviceError:serial:"), std::string::npos)
        << "valid high baudrate rejected during parsing: " << msg;
    }
  }

  // Zero baudrate must be rejected by the parser.
  EXPECT_THROW(
  {
    [[maybe_unused]] auto p =
    MAVConnInterface::open_url_no_connect("serial:///non-existent-mavros-test:0");
  },
    DeviceError);

  // Non-numeric baudrate must be rejected by the parser.
  EXPECT_THROW(
  {
    [[maybe_unused]] auto p =
    MAVConnInterface::open_url_no_connect("serial:///non-existent-mavros-test:abc");
  },
    DeviceError);
}

TEST(URL, open_url_udp)
{
  MAVConnInterface::Ptr udp;
  MAVConnUDP * udp_p;

  EXPECT_NO_THROW(
  {
    udp = MAVConnInterface::open_url("udp://localhost:45004@localhost:45005/?ids=2,241");
    udp_p = dynamic_cast<MAVConnUDP *>(udp.get());
    EXPECT_NE(udp_p, nullptr);
    udp->close();
  });

  EXPECT_NO_THROW(
  {
    udp = MAVConnInterface::open_url("udp://@localhost:45005");
    udp_p = dynamic_cast<MAVConnUDP *>(udp.get());
    EXPECT_NE(udp_p, nullptr);
    udp->close();
  });

  EXPECT_NO_THROW(
  {
    udp = MAVConnInterface::open_url("udp://localhost:45006@");
    udp_p = dynamic_cast<MAVConnUDP *>(udp.get());
    EXPECT_NE(udp_p, nullptr);
    udp->close();
  });

  EXPECT_THROW(
  {
    udp = MAVConnInterface::open_url("udp://localhost:45008");
  },
    DeviceError);

  EXPECT_THROW(
  {
    udp = MAVConnInterface::open_url("udp://localhost:0@localhost:14550");
  },
    DeviceError);

  EXPECT_THROW(
  {
    udp = MAVConnInterface::open_url("udp://localhost:65536@localhost:14550");
  },
    DeviceError);

  EXPECT_THROW(
  {
    udp = MAVConnInterface::open_url("udp://localhost:14550x@localhost:14550");
  },
    DeviceError);

  EXPECT_THROW(
  {
    udp = MAVConnInterface::open_url("udp://localhost:14550@localhost:14550/?ids=300,1");
  },
    DeviceError);

  EXPECT_THROW(
  {
    udp = MAVConnInterface::open_url("udp://localhost:14550@localhost:14550/?ids=-1,1");
  },
    DeviceError);

  EXPECT_THROW(
  {
    udp = MAVConnInterface::open_url("udp://localhost:14550@localhost:14550/?ids=a,1");
  },
    DeviceError);
}

TEST(URL, open_url_tcp)
{
  MAVConnInterface::Ptr tcp_server, tcp_client;

  MAVConnTCPServer * tcp_server_p;
  MAVConnTCPClient * tcp_client_p;

  EXPECT_NO_THROW(
  {
    tcp_server = MAVConnInterface::open_url("tcp-l://localhost:57606");
    tcp_server_p = dynamic_cast<MAVConnTCPServer *>(tcp_server.get());
    EXPECT_NE(tcp_server_p, nullptr);
  });

  EXPECT_NO_THROW(
  {
    tcp_client = MAVConnInterface::open_url("tcp://localhost:57606");
    tcp_client_p = dynamic_cast<MAVConnTCPClient *>(tcp_client.get());
    EXPECT_NE(tcp_client_p, nullptr);
  });

  if (tcp_client) {
    tcp_client->close();
  }
  if (tcp_server) {
    tcp_server->close();
  }

  EXPECT_THROW(
  {
    tcp_client = MAVConnInterface::open_url("tcp://localhost:0");
  },
    DeviceError);

  EXPECT_THROW(
  {
    tcp_client = MAVConnInterface::open_url("tcp://localhost:abc");
  },
    DeviceError);

  EXPECT_THROW(
  {
    tcp_client = MAVConnInterface::open_url("tcp://localhost:65536");
  },
    DeviceError);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
