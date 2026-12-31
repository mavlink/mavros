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
#include <fcntl.h>
#include <unistd.h>

#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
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
#if __has_include("../src/encoding.hpp")
#include "../src/encoding.hpp"
#endif
#include "../src/stream.hpp"
#include "../src/ws.hpp"

#ifdef MAVCONN_TEST_HAVE_OPENSSL
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <openssl/rsa.h>
#include <openssl/x509.h>
#include <openssl/x509v3.h>
#endif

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

  //! A second socket on a port that is already in use, to forge its address.
  explicit RawUDP(uint16_t shared_port)
  : socket(io)
  {
    socket.open(asio::ip::udp::v4());
    socket.set_option(asio::ip::udp::socket::reuse_address(true));
    socket.bind(asio::ip::udp::endpoint(asio::ip::address_v4::loopback(), shared_port));
  }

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

  //! Sizes of the datagrams waiting in the socket, and their bytes in order.
  std::vector<size_t> drain(std::vector<uint8_t> & bytes)
  {
    std::vector<size_t> sizes;
    std::array<uint8_t, 2048> buf;
    asio::ip::udp::endpoint from;
    asio::error_code ec;

    socket.non_blocking(true);
    for (;; ) {
      const size_t n = socket.receive_from(asio::buffer(buf), from, 0, ec);
      if (ec || n == 0) {
        break;
      }
      sizes.push_back(n);
      bytes.insert(bytes.end(), buf.begin(), buf.begin() + n);
    }
    return sizes;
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

  const int limit = MAVConnUDP::DEFAULT_MAX_PEERS;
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

// A server that is not there is not an error: the client keeps trying.
TEST_F(TCP, connect_error)
{
  MAVConnInterface::Ptr client;
  ASSERT_NO_THROW(client = std::make_shared<MAVConnTCPClient>(42, 200, "localhost", 57666));
  client->connect(MAVConnInterface::ReceivedCb());

  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  EXPECT_TRUE(client->is_open());
  EXPECT_FALSE(client->is_connected());
  EXPECT_TRUE(client->get_peers().empty());

  // nowhere to send to: dropped, not thrown
  EXPECT_NO_THROW(send_heartbeat(client.get()));

  client->close();
  EXPECT_FALSE(client->is_open());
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
  ASSERT_TRUE(wait_until([&]() {return client->is_connected();}));
  send_heartbeat(client.get());
  send_heartbeat(client.get());
  EXPECT_TRUE(wait_one());
  EXPECT_EQ(message_id, msgid);

  client->close();
  echo_server->close();
}

// The client connects when the server appears, notices when it goes away,
// and connects again when it is back.
TEST_F(TCP, client_follows_server_restarts)
{
  std::atomic<int> opened {0}, closed {0}, server_rx {0};

  auto client = std::make_shared<MAVConnTCPClient>(44, 200, "localhost", 57608);
  client->peer_event_cb = [&](PeerId peer, PeerEvent event) {
      EXPECT_EQ(peer, PEER_ANY);
      if (event == PeerEvent::opened) {
        opened++;
      } else {
        closed++;
      }
    };
  client->connect(MAVConnInterface::ReceivedCb());

  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_FALSE(client->is_connected());

  for (int round = 1; round <= 2; round++) {
    auto server = std::make_shared<MAVConnTCPServer>(42, 200, "0.0.0.0", 57608);
    server->connect([&](const mavlink_message_t *, const Framing) {server_rx++;});

    // the retry delay grows up to a few seconds here
    ASSERT_TRUE(
      wait_until([&]() {return client->is_connected();}, std::chrono::seconds(10)));
    EXPECT_EQ(opened, round);

    send_heartbeat(client.get());
    EXPECT_TRUE(wait_until([&]() {return server_rx >= round;}));

    server->close();
    ASSERT_TRUE(wait_until([&]() {return !client->is_connected();}));
    EXPECT_TRUE(wait_until([&]() {return closed >= round;}));
    EXPECT_TRUE(client->is_open());
  }

  client->close();
}

// Every accepted client is a peer: it can be addressed alone, and the server
// tells when it comes and goes.
TEST_F(TCP, server_clients_are_peers)
{
  std::mutex mtx;
  std::vector<PeerId> opened, closed, rx_from;
  std::atomic<int> rx1 {0}, rx2 {0};

  auto server = std::make_shared<MAVConnTCPServer>(42, 200, "0.0.0.0", 57609);
  server->peer_event_cb = [&](PeerId peer, PeerEvent event) {
      std::lock_guard<std::mutex> lock(mtx);
      (event == PeerEvent::opened ? opened : closed).push_back(peer);
    };
  server->peer_message_received_cb =
    [&](PeerId peer, const mavlink_message_t *, const Framing) {
      std::lock_guard<std::mutex> lock(mtx);
      rx_from.push_back(peer);
    };
  server->connect(MAVConnInterface::ReceivedCb());

  auto count = [&](std::vector<PeerId> & v) {
      std::lock_guard<std::mutex> lock(mtx);
      return v.size();
    };

  auto client1 = std::make_shared<MAVConnTCPClient>(44, 200, "localhost", 57609);
  client1->connect([&](const mavlink_message_t *, const Framing) {rx1++;});
  ASSERT_TRUE(wait_until([&]() {return count(opened) == 1;}));

  auto client2 = std::make_shared<MAVConnTCPClient>(45, 200, "localhost", 57609);
  client2->connect([&](const mavlink_message_t *, const Framing) {rx2++;});
  ASSERT_TRUE(wait_until([&]() {return count(opened) == 2;}));

  PeerId peer1, peer2;
  {
    std::lock_guard<std::mutex> lock(mtx);
    peer1 = opened[0];
    peer2 = opened[1];
  }
  EXPECT_NE(peer1, PEER_ANY);
  EXPECT_NE(peer2, PEER_ANY);
  EXPECT_NE(peer1, peer2);
  EXPECT_EQ(server->get_peers().size(), 2u);

  // messages are attributed to the client they came from
  ASSERT_TRUE(wait_until([&]() {return client2->is_connected();}));
  send_heartbeat(client2.get());
  ASSERT_TRUE(wait_until([&]() {return count(rx_from) == 1;}));
  {
    std::lock_guard<std::mutex> lock(mtx);
    EXPECT_EQ(rx_from[0], peer2);
  }

  mavlink::common::msg::HEARTBEAT hb = {};
  mavlink::mavlink_message_t msg;
  mavlink::MsgMap map(msg);
  mavlink::mavlink_status_t status {};
  auto mi = hb.get_message_info();
  hb.serialize(map);
  mavlink::mavlink_finalize_message_buffer(
    &msg, 1, 1, &status, mi.min_length, mi.length, mi.crc_extra);

  // to one peer
  server->send_message_to(peer1, &msg);
  ASSERT_TRUE(wait_until([&]() {return rx1 == 1;}));
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(rx2, 0);

  // to all of them
  server->send_message_to(PEER_ANY, &msg);
  EXPECT_TRUE(wait_until([&]() {return rx1 == 2 && rx2 == 1;}));

  // to nobody
  EXPECT_NO_THROW(server->send_message_to(PeerId(peer1 + peer2 + 1), &msg));

  client1->close();
  ASSERT_TRUE(wait_until([&]() {return count(closed) == 1;}));
  {
    std::lock_guard<std::mutex> lock(mtx);
    EXPECT_EQ(closed[0], peer1);
  }
  EXPECT_EQ(server->get_peers().size(), 1u);

  client2->close();
  server->close();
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

// The limit of learned peers comes from the URL, the fixed remote is not counted.
TEST(UDP_REMOTES, max_peers_from_url)
{
  std::atomic<int> server_rx {0};

  auto server = MAVConnInterface::open_url_no_connect(
    "udp://127.0.0.1:45062@127.0.0.1:45063/?max_peers=2&ids=1,240");
  server->connect([&](const mavlink_message_t *, const Framing) {server_rx++;});
  EXPECT_EQ(server->get_system_id(), 1);
  EXPECT_EQ(server->get_component_id(), 240);

  std::vector<std::unique_ptr<RawUDP>> senders;
  for (int i = 0; i < 4; i++) {
    senders.push_back(std::make_unique<RawUDP>());
    senders.back()->send_to(45062, heartbeat_frame(100 + i));
    ASSERT_TRUE(wait_until([&]() {return server_rx >= std::min(i + 1, 2);}));
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(server_rx, 2);
  // two learned and the one from the URL
  EXPECT_EQ(server->get_peers().size(), 3u);

  // more destinations than fit inline: a larger limit still reaches everyone
  auto wide = MAVConnInterface::open_url_no_connect("udp://127.0.0.1:45064@/?max_peers=40");
  wide->connect(MAVConnInterface::ReceivedCb());
  std::vector<std::unique_ptr<RawUDP>> many;
  for (int i = 0; i < 40; i++) {
    many.push_back(std::make_unique<RawUDP>());
    many.back()->send_to(45064, heartbeat_frame(100 + i));
  }
  ASSERT_TRUE(wait_until([&]() {return wide->get_peers().size() == 40u;}));
  send_heartbeat(wide.get());
  for (auto & sender : many) {
    EXPECT_TRUE(wait_until([&]() {return sender->received() >= 1;}));
  }

  MAVConnInterface::Ptr bad;
  EXPECT_THROW(bad = MAVConnInterface::open_url_no_connect("udp://127.0.0.1:45065@/?max_peers=0"),
    DeviceError);
  EXPECT_THROW(bad = MAVConnInterface::open_url_no_connect("udp://127.0.0.1:45065@/?max_peers=x"),
    DeviceError);
  EXPECT_THROW(
    bad = MAVConnInterface::open_url_no_connect("udp://127.0.0.1:45065@/?max_peers=70000"),
    DeviceError);

  server->close();
  wide->close();
}

// A datagram that claims to come from the link's own address is not a peer:
// the link would send everything to itself.
TEST(UDP_REMOTES, own_address_is_not_a_peer)
{
  std::atomic<int> rx {0};

  auto link = MAVConnInterface::open_url_no_connect("udp://127.0.0.1:45068@");
  link->connect([&](const mavlink_message_t *, const Framing) {rx++;});

  {
    RawUDP forger(45068);
    forger.send_to(45068, heartbeat_frame(7));

    // whichever of the two sockets gets it, nobody becomes a peer
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    EXPECT_TRUE(link->get_peers().empty());
  }

  RawUDP gcs;
  gcs.send_to(45068, heartbeat_frame(8));
  EXPECT_TRUE(wait_until([&]() {return link->get_peers().size() == 1u;}));

  link->close();
}

static bool have_ipv6_loopback()
{
  asio::io_context io;
  asio::ip::udp::socket socket(io);
  asio::error_code ec;

  socket.open(asio::ip::udp::v6(), ec);
  if (!ec) {
    socket.bind(asio::ip::udp::endpoint(asio::ip::address_v6::loopback(), 0), ec);
  }
  return !ec;
}

TEST(IPV6, url_parsing)
{
  MAVConnInterface::Ptr bad;
  EXPECT_THROW(bad = MAVConnInterface::open_url_no_connect("udp://[::1:45070@"), DeviceError);
  EXPECT_THROW(bad = MAVConnInterface::open_url_no_connect("udp://[]:45070@"), DeviceError);
  EXPECT_THROW(bad = MAVConnInterface::open_url_no_connect("udp://[::1]45070@"), DeviceError);
  EXPECT_THROW(bad = MAVConnInterface::open_url_no_connect("tcp-l://[::1]:x"), DeviceError);

  if (!have_ipv6_loopback()) {
    GTEST_SKIP() << "no IPv6 loopback here";
  }

  // one family per UDP socket, and broadcast is IPv4 only
  EXPECT_THROW(
    bad = MAVConnInterface::open_url_no_connect("udp://[::1]:45070@127.0.0.1:45071"), DeviceError);
  EXPECT_THROW(bad = MAVConnInterface::open_url_no_connect("udp-b://[::1]:45070@"), DeviceError);
}

TEST(IPV6, udp_tcp_and_websocket_links)
{
  if (!have_ipv6_loopback()) {
    GTEST_SKIP() << "no IPv6 loopback here";
  }

  struct Case
  {
    const char * server;
    const char * client;
  };

  for (const auto & c : {
    Case{"udp://[::1]:45072@", "udp://[::1]:45073@[::1]:45072"},
    Case{"tcp-l://[::1]:57630", "tcp://[::1]:57630"},
      // no path: the query follows the port
    Case{"ws-l://[::1]:57631?ids=1,240", "ws://[::1]:57631?ids=42,200"},
  })
  {
    std::atomic<int> client_rx {0};

    auto server = MAVConnInterface::open_url_no_connect(c.server);
    server->connect(
      [&](const mavlink_message_t * msg, const Framing) {
        server->send_message(msg);
      });
    auto client = MAVConnInterface::open_url_no_connect(c.client);
    client->connect([&](const mavlink_message_t *, const Framing) {client_rx++;});

    ASSERT_TRUE(wait_until([&]() {return client->is_connected();}, std::chrono::seconds(5))) <<
      c.client;
    send_heartbeat(client.get());
    EXPECT_TRUE(wait_until([&]() {return client_rx == 1;})) << c.client;

    const auto peers = server->get_peers();
    ASSERT_EQ(peers.size(), 1u) << c.server;
    EXPECT_EQ(peers[0].address.rfind("[::1]:", 0), 0u) << peers[0].address;

    client->close();
    server->close();
  }
}

// With ?batch= the messages waiting in the queue share datagrams.
TEST(UDP_REMOTES, batch_packs_queued_messages)
{
  // few enough to fit the receiving socket buffer even one per datagram
  const size_t count = 150;
  const size_t frame_len = heartbeat_frame(1).size();

  for (const char * query : {"", "?batch=on", "?batch=300"}) {
    RawUDP gcs;
    auto link = MAVConnInterface::open_url_no_connect(
      "udp://127.0.0.1:45066@" + gcs.endpoint() + "/" + query);
    link->connect(MAVConnInterface::ReceivedCb());

    std::vector<uint8_t> bytes;
    std::vector<size_t> sizes;

    // faster than the link can send them one by one; the receiver is emptied
    // on the way, its socket buffer does not hold that many small datagrams
    for (size_t i = 0; i < count; i++) {
      send_heartbeat(link.get());
      if (i % 25 == 24) {
        auto got = gcs.drain(bytes);
        sizes.insert(sizes.end(), got.begin(), got.end());
      }
    }
    ASSERT_TRUE(
      wait_until(
        [&]() {
          auto got = gcs.drain(bytes);
          sizes.insert(sizes.end(), got.begin(), got.end());
          return bytes.size() >= count * frame_len;
        }));

    // nothing lost, nothing cut: the stream is the messages in order
    ASSERT_EQ(bytes.size(), count * frame_len) << query;
    for (size_t i = 0; i < count; i++) {
      EXPECT_EQ(bytes[i * frame_len], 0xFD);
      EXPECT_EQ(bytes[i * frame_len + 4], static_cast<uint8_t>(bytes[4] + i)) << "sequence";
    }

    const size_t limit = std::string(query).empty() ? frame_len :
      std::string(query) == "?batch=on" ? MAVConnUDP::MAX_BATCH_SIZE : 300;
    for (size_t size : sizes) {
      EXPECT_LE(size, limit) << query;
      EXPECT_EQ(size % frame_len, 0u) << "whole messages only";
    }
    if (std::string(query).empty()) {
      EXPECT_EQ(sizes.size(), count);
    } else {
      EXPECT_LT(sizes.size(), count) << query;
    }

    link->close();
  }

  MAVConnInterface::Ptr bad;
  EXPECT_THROW(bad = MAVConnInterface::open_url_no_connect("udp://:45067@/?batch=100"),
    DeviceError);
  EXPECT_THROW(bad = MAVConnInterface::open_url_no_connect("udp://:45067@/?batch=1500"),
    DeviceError);
  EXPECT_THROW(bad = MAVConnInterface::open_url_no_connect("udp://:45067@/?batch=x"), DeviceError);
}

TEST(UTILS, inline_vector)
{
  utils::InlineVector<int, 4> v;
  EXPECT_TRUE(v.empty());

  for (int round = 0; round < 2; round++) {
    // within the inline storage, then spilled to the heap
    for (int n : {3, 10}) {
      for (int i = 0; i < n; i++) {
        v.push_back(i * 2);
      }
      ASSERT_EQ(v.size(), static_cast<size_t>(n));
      int expect = 0;
      for (int value : v) {
        EXPECT_EQ(value, expect);
        expect += 2;
      }
      EXPECT_EQ(v[n - 1], (n - 1) * 2);

      v.clear();
      EXPECT_TRUE(v.empty());
      EXPECT_EQ(v.begin(), v.end());
    }
  }
}

// UDP remotes are peers too: fixed from the URL, or learned and droppable.
TEST(UDP_REMOTES, remotes_are_peers)
{
  std::mutex mtx;
  std::vector<PeerId> opened, closed, rx_from;
  std::atomic<int> fixed_rx {0};

  auto server = std::make_shared<MAVConnUDP>(42, 200, "0.0.0.0", 45060, "localhost", 45061);
  server->peer_event_cb = [&](PeerId peer, PeerEvent event) {
      std::lock_guard<std::mutex> lock(mtx);
      (event == PeerEvent::opened ? opened : closed).push_back(peer);
    };
  server->peer_message_received_cb =
    [&](PeerId peer, const mavlink_message_t *, const Framing) {
      std::lock_guard<std::mutex> lock(mtx);
      rx_from.push_back(peer);
    };
  server->connect(MAVConnInterface::ReceivedCb());

  auto count = [&](std::vector<PeerId> & v) {
      std::lock_guard<std::mutex> lock(mtx);
      return v.size();
    };

  auto fixed = std::make_shared<MAVConnUDP>(44, 200, "0.0.0.0", 45061, "localhost", 45060);
  fixed->connect([&](const mavlink_message_t *, const Framing) {fixed_rx++;});

  // the remote from the URL is a peer from the start
  auto peers = server->get_peers();
  ASSERT_EQ(peers.size(), 1u);
  EXPECT_TRUE(peers[0].fixed);
  const PeerId fixed_id = peers[0].id;
  EXPECT_NE(fixed_id, PEER_ANY);
  EXPECT_EQ(count(opened), 1u);

  RawUDP learned;
  learned.send_to(45060, heartbeat_frame());
  ASSERT_TRUE(wait_until([&]() {return count(rx_from) == 1;}));

  peers = server->get_peers();
  ASSERT_EQ(peers.size(), 2u);
  EXPECT_FALSE(peers[1].fixed);
  EXPECT_EQ(peers[1].address, learned.endpoint());
  const PeerId learned_id = peers[1].id;
  {
    std::lock_guard<std::mutex> lock(mtx);
    EXPECT_EQ(rx_from[0], learned_id);
    ASSERT_EQ(opened.size(), 2u);
    EXPECT_EQ(opened[1], learned_id);
  }

  mavlink::common::msg::HEARTBEAT hb = {};
  mavlink::mavlink_message_t msg;
  mavlink::MsgMap map(msg);
  mavlink::mavlink_status_t status {};
  auto mi = hb.get_message_info();
  hb.serialize(map);
  mavlink::mavlink_finalize_message_buffer(
    &msg, 1, 1, &status, mi.min_length, mi.length, mi.crc_extra);

  // to the learned peer only
  server->send_message_to(learned_id, &msg);
  EXPECT_TRUE(wait_until([&]() {return learned.received() == 1;}));
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(fixed_rx, 0);

  // to the fixed peer only
  server->send_message_to(fixed_id, &msg);
  EXPECT_TRUE(wait_until([&]() {return fixed_rx == 1;}));
  EXPECT_EQ(learned.received(), 0u);

  // a fixed peer cannot be dropped, a learned one can
  server->drop_peer(fixed_id);
  EXPECT_EQ(server->get_peers().size(), 2u);
  server->drop_peer(learned_id);
  EXPECT_EQ(server->get_peers().size(), 1u);
  {
    std::lock_guard<std::mutex> lock(mtx);
    ASSERT_EQ(closed.size(), 1u);
    EXPECT_EQ(closed[0], learned_id);
  }

  server->send_message_to(learned_id, &msg);
  server->send_message_to(PEER_ANY, &msg);
  EXPECT_TRUE(wait_until([&]() {return fixed_rx == 2;}));
  EXPECT_EQ(learned.received(), 0u);

  // it comes back as a new peer when it talks again
  learned.send_to(45060, heartbeat_frame());
  ASSERT_TRUE(wait_until([&]() {return count(opened) == 3;}));
  EXPECT_EQ(server->get_peers().size(), 2u);

  server->close();
  fixed->close();
}

/* -*- WebSocket -*- */

TEST(WS, handshake_key)
{
  // the example of RFC 6455, section 1.3
  EXPECT_EQ(ws::accept_key("dGhlIHNhbXBsZSBub25jZQ=="), "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=");

  EXPECT_EQ(ws::base64_encode(reinterpret_cast<const uint8_t *>("f"), 1), "Zg==");
  EXPECT_EQ(ws::base64_encode(reinterpret_cast<const uint8_t *>("fo"), 2), "Zm8=");
  EXPECT_EQ(ws::base64_encode(reinterpret_cast<const uint8_t *>("foo"), 3), "Zm9v");
  EXPECT_EQ(ws::make_key().size(), 24u);
  EXPECT_NE(ws::make_key(), ws::make_key());
}

TEST(WS, handshake_messages)
{
  std::string key, err;
  bool subprotocol = false;

  const auto request = ws::make_client_request("example.org:5760", "/mavlink",
    "AAAAAAAAAAAAAAAAAAAAAA==");
  ASSERT_TRUE(ws::parse_client_request(request, key, subprotocol, err)) << err;
  EXPECT_EQ(key, "AAAAAAAAAAAAAAAAAAAAAA==");
  EXPECT_TRUE(subprotocol);

  EXPECT_TRUE(ws::check_server_response(ws::make_server_response(key, true), key, err)) << err;
  EXPECT_TRUE(ws::check_server_response(ws::make_server_response(key, false), key, err)) << err;
  EXPECT_FALSE(ws::check_server_response(ws::make_server_response("x", true), key, err));
  EXPECT_FALSE(ws::check_server_response(ws::make_server_reject(), key, err));

  // header names and tokens are case-insensitive, the subprotocol is optional
  const std::string browser =
    "GET / HTTP/1.1\r\n"
    "host: localhost\r\n"
    "UPGRADE: WebSocket\r\n"
    "connection: keep-alive, Upgrade\r\n"
    "sec-websocket-key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
    "sec-websocket-version: 13\r\n"
    "\r\n";
  ASSERT_TRUE(ws::parse_client_request(browser, key, subprotocol, err)) << err;
  EXPECT_FALSE(subprotocol);

  EXPECT_FALSE(ws::parse_client_request("GET / HTTP/1.1\r\nHost: x\r\n\r\n", key, subprotocol,
    err));
  EXPECT_FALSE(
    ws::parse_client_request(
      "POST / HTTP/1.1\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
      "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n",
      key, subprotocol, err));
  EXPECT_FALSE(
    ws::parse_client_request(
      "GET / HTTP/1.1\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
      "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 8\r\n\r\n",
      key, subprotocol, err));
  EXPECT_FALSE(
    ws::parse_client_request(
      "GET / HTTP/1.1\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
      "Sec-WebSocket-Key: short\r\nSec-WebSocket-Version: 13\r\n\r\n",
      key, subprotocol, err));
}

namespace
{
struct WsCollect : public ws::Events
{
  std::vector<uint8_t> data;
  std::vector<std::vector<uint8_t>> pings;
  int closes {0};

  void on_ws_data(const uint8_t * d, size_t len) override
  {
    data.insert(data.end(), d, d + len);
  }
  void on_ws_ping(const uint8_t * d, size_t len) override
  {
    pings.emplace_back(d, d + len);
  }
  void on_ws_close() override
  {
    closes++;
  }
};

//! One WebSocket frame, the way a peer would put it on the wire.
std::vector<uint8_t> ws_frame(
  uint8_t first_byte, const std::vector<uint8_t> & payload, bool masked)
{
  const uint8_t mask[4] = {0x12, 0x34, 0x56, 0x78};
  std::vector<uint8_t> out(ws::MAX_HEADER_SIZE);

  size_t n = ws::encode_header(
    out.data(), static_cast<ws::Opcode>(first_byte & 0x0f), payload.size(),
    masked ? mask : nullptr);
  out[0] = first_byte;
  out.resize(n);

  out.insert(out.end(), payload.begin(), payload.end());
  if (masked) {
    ws::apply_mask(out.data() + n, payload.size(), mask);
  }
  return out;
}

bool ws_feed(ws::Decoder & dec, std::vector<uint8_t> bytes, WsCollect & out, size_t chunk = 0)
{
  std::string err;
  if (chunk == 0) {
    return dec.feed(bytes.data(), bytes.size(), out, err);
  }
  for (size_t i = 0; i < bytes.size(); i += chunk) {
    if (!dec.feed(&bytes[i], std::min(chunk, bytes.size() - i), out, err)) {
      return false;
    }
  }
  return true;
}
}  // namespace

TEST(WS, decoder_frames)
{
  std::vector<uint8_t> big(70000);
  for (size_t i = 0; i < big.size(); i++) {
    big[i] = static_cast<uint8_t>(i * 7);
  }

  // every header size, masked and not, whole and byte by byte
  for (bool masked : {false, true}) {
    for (size_t chunk : {size_t(0), size_t(1), size_t(7)}) {
      ws::Decoder dec(masked);
      WsCollect out;
      std::vector<uint8_t> wire, expect;

      for (size_t len : {size_t(0), size_t(5), size_t(125), size_t(126), size_t(300), big.size()}) {
        std::vector<uint8_t> payload(big.begin(), big.begin() + len);
        auto f = ws_frame(0x82, payload, masked);
        wire.insert(wire.end(), f.begin(), f.end());
        expect.insert(expect.end(), payload.begin(), payload.end());
      }

      ASSERT_TRUE(ws_feed(dec, wire, out, chunk));
      EXPECT_EQ(out.data, expect);
    }
  }
}

TEST(WS, decoder_fragments_and_control)
{
  ws::Decoder dec(true);
  WsCollect out;
  std::vector<uint8_t> wire;

  auto add = [&](std::vector<uint8_t> f) {wire.insert(wire.end(), f.begin(), f.end());};

  add(ws_frame(0x02, {1, 2, 3}, true));       // binary, not final
  add(ws_frame(0x89, {9, 9}, true));          // ping in the middle of the message
  add(ws_frame(0x00, {4, 5}, true));          // continuation
  add(ws_frame(0x8A, {}, true));              // unsolicited pong
  add(ws_frame(0x80, {6}, true));             // final continuation
  add(ws_frame(0x88, {0x03, 0xe8}, true));    // close, code 1000

  ASSERT_TRUE(ws_feed(dec, wire, out, 3));
  EXPECT_EQ(out.data, (std::vector<uint8_t>{1, 2, 3, 4, 5, 6}));
  ASSERT_EQ(out.pings.size(), 1u);
  EXPECT_EQ(out.pings[0], (std::vector<uint8_t>{9, 9}));
  EXPECT_EQ(out.closes, 1);
}

TEST(WS, decoder_rejects_violations)
{
  auto rejected = [](bool expect_masked, std::vector<uint8_t> wire) {
      ws::Decoder dec(expect_masked);
      WsCollect out;
      return !ws_feed(dec, wire, out);
    };

  EXPECT_TRUE(rejected(true, ws_frame(0x82, {1}, false)));        // client must mask
  EXPECT_TRUE(rejected(false, ws_frame(0x82, {1}, true)));        // server must not
  EXPECT_TRUE(rejected(true, ws_frame(0x81, {'h', 'i'}, true)));  // text
  EXPECT_TRUE(rejected(true, ws_frame(0xC2, {1}, true)));         // RSV1: compression
  EXPECT_TRUE(rejected(true, ws_frame(0x83, {1}, true)));         // reserved opcode
  EXPECT_TRUE(rejected(true, ws_frame(0x80, {1}, true)));         // continuation of nothing
  EXPECT_TRUE(rejected(true, ws_frame(0x09, {1}, true)));         // fragmented ping
  EXPECT_TRUE(rejected(true, ws_frame(0x89, std::vector<uint8_t>(126), true)));  // long ping

  // a data frame while a fragmented message is open
  {
    auto wire = ws_frame(0x02, {1}, true);
    auto second = ws_frame(0x82, {2}, true);
    wire.insert(wire.end(), second.begin(), second.end());
    EXPECT_TRUE(rejected(true, wire));
  }

  // a frame that claims more than we accept, before any of it arrives
  {
    std::vector<uint8_t> hdr(ws::MAX_HEADER_SIZE);
    const uint8_t mask[4] = {};
    hdr.resize(ws::encode_header(hdr.data(), ws::Opcode::binary, ws::MAX_FRAME_SIZE + 1, mask));
    EXPECT_TRUE(rejected(true, hdr));
  }
}

//! Blocking TCP client on loopback, to speak WebSocket by hand.
class RawTCP
{
public:
  explicit RawTCP(uint16_t port)
  : socket(io)
  {
    socket.connect(asio::ip::tcp::endpoint(asio::ip::address_v4::loopback(), port));
  }

  void send(const std::vector<uint8_t> & data)
  {
    asio::write(socket, asio::buffer(data));
  }

  void send(const std::string & data)
  {
    asio::write(socket, asio::buffer(data));
  }

  //! Send without reading anything back; false once the other side hung up.
  bool try_send(const std::vector<uint8_t> & data)
  {
    asio::error_code ec;
    socket.non_blocking(false);
    asio::write(socket, asio::buffer(data), ec);
    return !ec;
  }

  //! Read until the text shows up, the connection ends or time is out.
  std::string read_until(const std::string & what)
  {
    std::string got;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);

    socket.non_blocking(true);
    while (got.find(what) == std::string::npos && std::chrono::steady_clock::now() < deadline) {
      std::array<char, 1024> buf;
      asio::error_code ec;
      const size_t n = socket.read_some(asio::buffer(buf), ec);
      if (ec == asio::error::would_block) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        continue;
      }
      if (ec) {
        eof = true;
        break;
      }
      got.append(buf.data(), n);
    }
    return got;
  }

  //! Read that many bytes.
  std::vector<uint8_t> read_exact(size_t count)
  {
    std::vector<uint8_t> got;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);

    socket.non_blocking(true);
    while (got.size() < count && std::chrono::steady_clock::now() < deadline) {
      std::array<uint8_t, 1024> buf;
      asio::error_code ec;
      const size_t n = socket.read_some(
        asio::buffer(buf.data(), std::min(buf.size(), count - got.size())), ec);
      if (ec == asio::error::would_block) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        continue;
      }
      if (ec) {
        eof = true;
        break;
      }
      got.insert(got.end(), buf.data(), buf.data() + n);
    }
    return got;
  }

  bool eof {false};

private:
  asio::io_context io;
  asio::ip::tcp::socket socket;
};

// The limit of clients comes from the URL.
TEST_F(TCP, max_peers_from_url)
{
  auto server = MAVConnInterface::open_url_no_connect("tcp-l://127.0.0.1:57610/?max_peers=1");
  server->connect(MAVConnInterface::ReceivedCb());

  auto first = std::make_shared<MAVConnTCPClient>(44, 200, "127.0.0.1", 57610);
  first->connect(MAVConnInterface::ReceivedCb());
  ASSERT_TRUE(wait_until([&]() {return server->get_peers().size() == 1u;}));

  // accepted by the system, then hung up on
  RawTCP second(57610);
  second.read_until("never");
  EXPECT_TRUE(second.eof);
  EXPECT_EQ(server->get_peers().size(), 1u);
  EXPECT_TRUE(first->is_connected());

  // a place is free again when the first one leaves
  first->close();
  ASSERT_TRUE(wait_until([&]() {return server->get_peers().empty();}));
  auto third = std::make_shared<MAVConnTCPClient>(45, 200, "127.0.0.1", 57610);
  third->connect(MAVConnInterface::ReceivedCb());
  EXPECT_TRUE(wait_until([&]() {return server->get_peers().size() == 1u;}));

  MAVConnInterface::Ptr bad;
  EXPECT_THROW(
    bad = MAVConnInterface::open_url_no_connect("tcp-l://127.0.0.1:57611/?max_peers=-1"),
    DeviceError);

  third->close();
  server->close();
}

// A client that stops reading is disconnected when its queue is full. The
// other clients keep getting every message.
TEST_F(TCP, stalled_client_is_disconnected)
{
  std::atomic<int> good_rx {0};

  auto server = MAVConnInterface::open_url_no_connect("tcp-l://127.0.0.1:57612");
  server->connect(MAVConnInterface::ReceivedCb());

  // accepted first, so it is ahead of the good one in the list
  RawTCP stalled(57612);
  ASSERT_TRUE(wait_until([&]() {return server->get_peers().size() == 1u;}));

  auto good = std::make_shared<MAVConnTCPClient>(44, 200, "127.0.0.1", 57612);
  good->connect([&](const mavlink_message_t *, const Framing) {good_rx++;});
  ASSERT_TRUE(wait_until([&]() {return server->get_peers().size() == 2u;}));

  // fill the socket buffers of the one that does not read, then its queue
  int sent = 0;
  for (; sent < 3000000 && server->get_peers().size() == 2u; sent++) {
    ASSERT_NO_THROW(send_heartbeat(server.get()));
    if (sent % 512 == 511) {
      // let the good client keep up
      ASSERT_TRUE(wait_until([&]() {return good_rx >= sent - 400;}, std::chrono::seconds(5)));
    }
  }
  EXPECT_TRUE(wait_until([&]() {return server->get_peers().size() == 1u;}));
  EXPECT_TRUE(good->is_connected());

  // nothing was lost for the good one
  EXPECT_TRUE(wait_until([&]() {return good_rx == sent;}, std::chrono::seconds(5))) <<
    good_rx << " of " << sent;

  good->close();
  server->close();
}

// Pings are answered, but the answers are not piled up for a peer that does
// not read them.
TEST(WS, ping_flood_is_cut_off)
{
  auto server = MAVConnInterface::open_url_no_connect("ws-l://127.0.0.1:57632");
  server->connect(MAVConnInterface::ReceivedCb());

  RawTCP client(57632);
  client.send(
    std::string(
      "GET / HTTP/1.1\r\n"
      "Host: 127.0.0.1:57632\r\n"
      "Upgrade: websocket\r\n"
      "Connection: Upgrade\r\n"
      "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
      "Sec-WebSocket-Version: 13\r\n"
      "\r\n"));
  ASSERT_NE(client.read_until("\r\n\r\n").find(" 101 "), std::string::npos);
  ASSERT_TRUE(wait_until([&]() {return server->get_peers().size() == 1u;}));

  std::vector<uint8_t> pings;
  const std::vector<uint8_t> payload(125, 0x55);
  for (int i = 0; i < 64; i++) {
    const auto ping = ws_frame(0x89, payload, true);
    pings.insert(pings.end(), ping.begin(), ping.end());
  }

  // never reads the pongs: megabytes of them would have to be kept
  bool alive = true;
  for (int i = 0; i < 20000 && alive && !server->get_peers().empty(); i++) {
    alive = client.try_send(pings);
  }
  EXPECT_TRUE(wait_until([&]() {return server->get_peers().empty();}));

  server->close();
}

TEST(WS, link_echo)
{
  std::atomic<int> client_rx {0};
  std::atomic<bool> all_ok {true};

  auto server = MAVConnInterface::open_url_no_connect("ws-l://127.0.0.1:57620");
  server->connect(
    [&](const mavlink_message_t * msg, const Framing) {
      server->send_message(msg);
    });

  auto client = MAVConnInterface::open_url_no_connect("ws://127.0.0.1:57620/mavlink");
  client->connect(
    [&](const mavlink_message_t * msg, const Framing framing) {
      if (framing != Framing::ok || msg->msgid != mavlink::common::msg::HEARTBEAT::MSG_ID) {
        all_ok = false;
      }
      client_rx++;
    });

  ASSERT_TRUE(wait_until([&]() {return client->is_connected();}));
  ASSERT_EQ(server->get_peers().size(), 1u);

  for (int i = 0; i < 50; i++) {
    send_heartbeat(client.get());
  }
  EXPECT_TRUE(wait_until([&]() {return client_rx == 50;}));
  EXPECT_TRUE(all_ok);

  client->close();
  EXPECT_TRUE(wait_until([&]() {return server->get_peers().empty();}));
  server->close();
}

// The server side against a client that is not ours.
TEST(WS, server_speaks_rfc6455)
{
  std::atomic<int> server_rx {0};

  auto server = MAVConnInterface::open_url_no_connect("ws-l://127.0.0.1:57621");
  server->connect(
    [&](const mavlink_message_t * msg, const Framing framing) {
      if (framing == Framing::ok) {
        server_rx++;
        server->send_message(msg);
      }
    });

  RawTCP client(57621);
  client.send(
    std::string(
      "GET /chat HTTP/1.1\r\n"
      "Host: 127.0.0.1:57621\r\n"
      "Upgrade: websocket\r\n"
      "Connection: Upgrade\r\n"
      "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\n"
      "Sec-WebSocket-Version: 13\r\n"
      "\r\n"));

  const auto response = client.read_until("\r\n\r\n");
  EXPECT_NE(response.find("HTTP/1.1 101"), std::string::npos) << response;
  EXPECT_NE(response.find("Sec-WebSocket-Accept: s3pPLMBiTxaQ9kYGzzhZRbK+xOo=\r\n"),
    std::string::npos);
  // we did not offer a subprotocol, the server must not select one
  EXPECT_EQ(response.find("Sec-WebSocket-Protocol"), std::string::npos);

  // two heartbeats in one message, cut into fragments in the middle of a frame
  const auto hb = heartbeat_frame();
  std::vector<uint8_t> two(hb);
  two.insert(two.end(), hb.begin(), hb.end());
  const std::vector<uint8_t> part1(two.begin(), two.begin() + 5);
  const std::vector<uint8_t> part2(two.begin() + 5, two.end());

  client.send(ws_frame(0x02, part1, true));
  client.send(ws_frame(0x89, {'h', 'i'}, true));
  client.send(ws_frame(0x80, part2, true));
  EXPECT_TRUE(wait_until([&]() {return server_rx == 2;}));

  // pong first: it was asked for before the messages were complete
  const auto pong = client.read_exact(4);
  EXPECT_EQ(pong, (std::vector<uint8_t>{0x8A, 0x02, 'h', 'i'}));

  // echo: unmasked binary frames, one message each
  for (int i = 0; i < 2; i++) {
    const auto hdr = client.read_exact(2);
    ASSERT_EQ(hdr.size(), 2u);
    EXPECT_EQ(hdr[0], 0x82);
    EXPECT_EQ(hdr[1], hb.size());
    const auto body = client.read_exact(hdr[1]);
    EXPECT_EQ(body.size(), hb.size());
    EXPECT_EQ(body[0], hb[0]);
  }

  // close is answered with close, then the server hangs up
  client.send(ws_frame(0x88, {0x03, 0xe8}, true));
  const auto close = client.read_exact(2);
  EXPECT_EQ(close, (std::vector<uint8_t>{0x88, 0x00}));
  EXPECT_TRUE(wait_until([&]() {return server->get_peers().empty();}));

  server->close();
}

TEST(WS, server_rejects_non_websocket)
{
  std::atomic<int> server_rx {0};

  auto server = MAVConnInterface::open_url_no_connect("ws-l://127.0.0.1:57622");
  server->connect([&](const mavlink_message_t *, const Framing) {server_rx++;});

  // plain HTTP
  {
    RawTCP client(57622);
    client.send(std::string("GET / HTTP/1.1\r\nHost: 127.0.0.1\r\n\r\n"));
    const auto response = client.read_until("\r\n\r\n");
    EXPECT_NE(response.find("HTTP/1.1 400"), std::string::npos) << response;
    client.read_until("never");
    EXPECT_TRUE(client.eof);
  }

  // raw MAVLink, as if it was a tcp-l port: nothing is parsed, the head limit ends it
  {
    RawTCP client(57622);
    const auto hb = heartbeat_frame();
    for (size_t sent = 0; sent <= ws::MAX_HANDSHAKE_SIZE + hb.size(); sent += hb.size()) {
      client.send(hb);
    }
    client.read_until("never");
    EXPECT_TRUE(client.eof);
  }

  // an unmasked frame after a good handshake
  {
    RawTCP client(57622);
    client.send(ws::make_client_request("127.0.0.1", "/", ws::make_key()));
    EXPECT_NE(client.read_until("\r\n\r\n").find("HTTP/1.1 101"), std::string::npos);
    EXPECT_TRUE(wait_until([&]() {return server->get_peers().size() == 1;}));

    client.send(ws_frame(0x82, heartbeat_frame(), false));
    client.read_until("never");
    EXPECT_TRUE(client.eof);
  }

  EXPECT_EQ(server_rx, 0);
  EXPECT_TRUE(wait_until([&]() {return server->get_peers().empty();}));

  server->close();
}

#ifdef MAVCONN_TEST_HAVE_OPENSSL
//! Self-signed certificate for localhost, made for the test run.
class TestCert
{
public:
  TestCert()
  {
    char tmpl[] = "/tmp/mavconn-test-XXXXXX";
    dir = ::mkdtemp(tmpl);
    cert = dir + "/cert.pem";
    key = dir + "/key.pem";

    EVP_PKEY * pkey = EVP_RSA_gen(2048);
    X509 * x509 = X509_new();

    ASN1_INTEGER_set(X509_get_serialNumber(x509), 1);
    X509_gmtime_adj(X509_getm_notBefore(x509), -60);
    X509_gmtime_adj(X509_getm_notAfter(x509), 3600);
    X509_set_pubkey(x509, pkey);

    X509_NAME * name = X509_get_subject_name(x509);
    X509_NAME_add_entry_by_txt(
      name, "CN", MBSTRING_ASC, reinterpret_cast<const unsigned char *>("localhost"), -1, -1, 0);
    X509_set_issuer_name(x509, name);

    X509V3_CTX ctx;
    X509V3_set_ctx_nodb(&ctx);
    X509V3_set_ctx(&ctx, x509, x509, nullptr, nullptr, 0);
    X509_EXTENSION * san = X509V3_EXT_conf_nid(
      nullptr, &ctx, NID_subject_alt_name, "DNS:localhost,IP:127.0.0.1");
    X509_add_ext(x509, san, -1);
    X509_EXTENSION_free(san);

    X509_sign(x509, pkey, EVP_sha256());

    FILE * f = ::fopen(key.c_str(), "wb");
    PEM_write_PrivateKey(f, pkey, nullptr, nullptr, 0, nullptr, nullptr);
    ::fclose(f);
    f = ::fopen(cert.c_str(), "wb");
    PEM_write_X509(f, x509);
    ::fclose(f);

    X509_free(x509);
    EVP_PKEY_free(pkey);
  }

  ~TestCert()
  {
    ::remove(cert.c_str());
    ::remove(key.c_str());
    ::rmdir(dir.c_str());
  }

  std::string dir, cert, key;
};

TEST(WSS, link_echo_and_verification)
{
  if (!detail::tls_supported()) {
    GTEST_SKIP() << "libmavconn is built without TLS";
  }

  TestCert tc;
  std::atomic<int> client_rx {0}, untrusting_rx {0};

  auto server = MAVConnInterface::open_url_no_connect(
    "wss-l://127.0.0.1:57623/?cert=" + tc.cert + "&key=" + tc.key);
  server->connect(
    [&](const mavlink_message_t * msg, const Framing) {
      server->send_message(msg);
    });

  // trusts the test certificate
  auto client = MAVConnInterface::open_url_no_connect("wss://localhost:57623/?ca=" + tc.cert);
  client->connect([&](const mavlink_message_t *, const Framing) {client_rx++;});

  ASSERT_TRUE(wait_until([&]() {return client->is_connected();}, std::chrono::seconds(5)));
  send_heartbeat(client.get());
  send_heartbeat(client.get());
  EXPECT_TRUE(wait_until([&]() {return client_rx == 2;}));

  // system trust store: the self-signed certificate is refused
  auto untrusting = MAVConnInterface::open_url_no_connect("wss://localhost:57623/");
  untrusting->connect([&](const mavlink_message_t *, const Framing) {untrusting_rx++;});
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  EXPECT_FALSE(untrusting->is_connected());
  untrusting->close();

  // right CA, wrong name
  auto wrong_name = MAVConnInterface::open_url_no_connect(
    "wss://localhost.localdomain:57623/?ca=" + tc.cert);
  wrong_name->connect(MAVConnInterface::ReceivedCb());
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  EXPECT_FALSE(wrong_name->is_connected());
  wrong_name->close();

  // server_name= is what the certificate is checked against, whatever the
  // host of the URL is
  auto misnamed = MAVConnInterface::open_url_no_connect(
    "wss://localhost:57623/?server_name=gcs.example.org&ca=" + tc.cert);
  misnamed->connect(MAVConnInterface::ReceivedCb());
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  EXPECT_FALSE(misnamed->is_connected());
  misnamed->close();

  auto named_ip = MAVConnInterface::open_url_no_connect(
    "wss://127.0.0.1:57623/?server_name=localhost&ca=" + tc.cert);
  named_ip->connect(MAVConnInterface::ReceivedCb());
  EXPECT_TRUE(wait_until([&]() {return named_ip->is_connected();}, std::chrono::seconds(5)));
  named_ip->close();

  // explicitly not verifying
  auto careless = MAVConnInterface::open_url_no_connect("wss://127.0.0.1:57623/?verify=none");
  careless->connect(MAVConnInterface::ReceivedCb());
  EXPECT_TRUE(wait_until([&]() {return careless->is_connected();}, std::chrono::seconds(5)));
  careless->close();

  // a plain ws client cannot talk to it
  auto plain = MAVConnInterface::open_url_no_connect("ws://127.0.0.1:57623/");
  plain->connect(MAVConnInterface::ReceivedCb());
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  EXPECT_FALSE(plain->is_connected());
  plain->close();

  EXPECT_EQ(untrusting_rx, 0);
  client->close();
  server->close();
}

// Mutual TLS: with verify=peer the server lets in only clients that hold a
// certificate signed by its ca=. A CA alone does not ask for one.
TEST(WSS, server_requires_client_certificate)
{
  if (!detail::tls_supported()) {
    GTEST_SKIP() << "libmavconn is built without TLS";
  }

  // the self-signed test certificate is its own CA; the other one is a stranger
  TestCert tc, other;
  std::atomic<int> server_rx {0};

  auto server = MAVConnInterface::open_url_no_connect(
    "wss-l://127.0.0.1:57626/?cert=" + tc.cert + "&key=" + tc.key + "&ca=" + tc.cert +
    "&verify=peer");
  server->connect([&](const mavlink_message_t *, const Framing) {server_rx++;});

  // the same without verify=peer: anybody may connect
  auto open_server = MAVConnInterface::open_url_no_connect(
    "wss-l://127.0.0.1:57627/?cert=" + tc.cert + "&key=" + tc.key + "&ca=" + tc.cert);
  open_server->connect(MAVConnInterface::ReceivedCb());
  auto guest = MAVConnInterface::open_url_no_connect("wss://localhost:57627/?ca=" + tc.cert);
  guest->connect(MAVConnInterface::ReceivedCb());
  EXPECT_TRUE(wait_until([&]() {return guest->is_connected();}, std::chrono::seconds(5)));
  guest->close();
  open_server->close();

  MAVConnInterface::Ptr bad;
  EXPECT_THROW(
    bad = MAVConnInterface::open_url_no_connect(
      "wss-l://127.0.0.1:57628/?cert=" + tc.cert + "&key=" + tc.key + "&verify=peer"),
    DeviceError);

  // no certificate
  auto anonymous = MAVConnInterface::open_url_no_connect("wss://localhost:57626/?ca=" + tc.cert);
  anonymous->connect(MAVConnInterface::ReceivedCb());
  // a certificate the server's CA did not sign
  auto stranger = MAVConnInterface::open_url_no_connect(
    "wss://localhost:57626/?ca=" + tc.cert + "&cert=" + other.cert + "&key=" + other.key);
  stranger->connect(MAVConnInterface::ReceivedCb());

  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  EXPECT_FALSE(anonymous->is_connected());
  EXPECT_FALSE(stranger->is_connected());
  EXPECT_TRUE(server->get_peers().empty());
  anonymous->close();
  stranger->close();

  auto member = MAVConnInterface::open_url_no_connect(
    "wss://localhost:57626/?ca=" + tc.cert + "&cert=" + tc.cert + "&key=" + tc.key);
  member->connect(MAVConnInterface::ReceivedCb());
  ASSERT_TRUE(wait_until([&]() {return member->is_connected();}, std::chrono::seconds(5)));
  EXPECT_EQ(server->get_peers().size(), 1u);
  send_heartbeat(member.get());
  EXPECT_TRUE(wait_until([&]() {return server_rx == 1;}));

  member->close();
  server->close();
}

TEST(WSS, url_errors)
{
  if (!detail::tls_supported()) {
    GTEST_SKIP() << "libmavconn is built without TLS";
  }

  TestCert tc;
  MAVConnInterface::Ptr link;

  // a server needs a certificate and a key
  EXPECT_THROW(link = MAVConnInterface::open_url_no_connect("wss-l://127.0.0.1:57624"),
    DeviceError);
  EXPECT_THROW(
    link = MAVConnInterface::open_url_no_connect("wss-l://127.0.0.1:57624/?cert=" + tc.cert),
    DeviceError);
  EXPECT_THROW(
    link = MAVConnInterface::open_url_no_connect(
      "wss-l://127.0.0.1:57624/?cert=/nonexistent.pem&key=/nonexistent.pem"),
    DeviceError);
  // key that does not belong to the certificate file format
  EXPECT_THROW(
    link = MAVConnInterface::open_url_no_connect(
      "wss-l://127.0.0.1:57624/?cert=" + tc.cert + "&key=" + tc.cert),
    DeviceError);
  EXPECT_THROW(
    link = MAVConnInterface::open_url_no_connect("wss://localhost:57624/?verify=maybe"),
    DeviceError);
  EXPECT_THROW(
    link = MAVConnInterface::open_url_no_connect("wss://localhost:57624/?ca=/nonexistent.pem"),
    DeviceError);
}
#endif  // MAVCONN_TEST_HAVE_OPENSSL

TEST(WSS, unsupported_build_is_reported)
{
  if (detail::tls_supported()) {
    GTEST_SKIP() << "libmavconn is built with TLS";
  }

  MAVConnInterface::Ptr link;
  EXPECT_THROW(link = MAVConnInterface::open_url_no_connect("wss://localhost:57625/"), DeviceError);
  EXPECT_THROW(link = MAVConnInterface::open_url_no_connect("wss-l://localhost:57625/"),
    DeviceError);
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

//! HEARTBEAT with a number in it, to tell the messages apart on the other side.
static void send_numbered_heartbeat(MAVConnInterface * ip, uint32_t number)
{
  mavlink::common::msg::HEARTBEAT hb = {};
  hb.custom_mode = number;
  ip->send_message(hb);
}

//! Take the whole frames out of the stream, and the numbers out of the frames.
static void take_heartbeat_numbers(std::vector<uint8_t> & stream, std::vector<uint32_t> & numbers)
{
  size_t pos = 0;
  while (stream.size() - pos >= 12) {
    ASSERT_EQ(stream[pos], 0xFD) << "the stream is whole frames";
    const size_t len = stream[pos + 1];
    if (stream.size() - pos < 12 + len) {
      break;
    }

    // custom_mode comes first; zero bytes at the end of a payload are not sent
    uint32_t number = 0;
    for (size_t i = 0; i < 4 && i < len; i++) {
      number |= static_cast<uint32_t>(stream[pos + 10 + i]) << (8 * i);
    }
    numbers.push_back(number);
    pos += 12 + len;
  }
  stream.erase(stream.begin(), stream.begin() + pos);
}

//! What a link that dropped from a full queue has delivered: the newest
//! messages, in order, and none more than once.
static void expect_newest_delivered(
  const std::vector<uint32_t> & numbers, uint32_t sent, size_t dropped)
{
  ASSERT_GT(dropped, 0u);
  ASSERT_EQ(numbers.size(), sent - dropped);
  EXPECT_EQ(numbers.back(), sent - 1) << "the newest message is not the one dropped";
  for (size_t i = 1; i < numbers.size(); i++) {
    ASSERT_LT(numbers[i - 1], numbers[i]) << "at " << i;
  }
}

#if defined(__linux__)
TEST(SERIAL, full_queue_drops_oldest)
{
  // a pty nobody reads from: the link stalls once the kernel has enough
  const int master = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
  ASSERT_GE(master, 0);
  ASSERT_EQ(::grantpt(master), 0);
  ASSERT_EQ(::unlockpt(master), 0);

  auto serial = std::make_shared<MAVConnSerial>(42, 200, ::ptsname(master), 57600);
  serial->connect(MAVConnInterface::ReceivedCb());

  uint32_t sent = 0;
  for (; sent < 500000 && serial->get_iostat().tx_dropped_msgs < 100; sent++) {
    ASSERT_NO_THROW(send_numbered_heartbeat(serial.get(), sent));
  }
  const size_t dropped = serial->get_iostat().tx_dropped_msgs;

  // now read: what is left in the queue follows
  std::vector<uint8_t> stream;
  std::vector<uint32_t> numbers;
  wait_until(
    [&]() {
      uint8_t buf[4096];
      ssize_t n;
      while ((n = ::read(master, buf, sizeof(buf))) > 0) {
        stream.insert(stream.end(), buf, buf + n);
      }
      take_heartbeat_numbers(stream, numbers);
      return numbers.size() >= sent - dropped;
    }, std::chrono::seconds(10));

  expect_newest_delivered(numbers, sent, dropped);
  EXPECT_TRUE(serial->is_open());

  serial->close();
  ::close(master);
}
#endif

TEST_F(TCP, client_full_queue_drops_oldest)
{
  asio::io_context io;
  asio::ip::tcp::acceptor acceptor(
    io, asio::ip::tcp::endpoint(asio::ip::address_v4::loopback(), 57640));

  auto client = std::make_shared<MAVConnTCPClient>(44, 200, "127.0.0.1", 57640);
  client->connect(MAVConnInterface::ReceivedCb());

  // a server that does not read, until the client has dropped something
  asio::ip::tcp::socket peer(io);
  acceptor.accept(peer);
  ASSERT_TRUE(wait_until([&]() {return client->is_connected();}));

  uint32_t sent = 0;
  for (; sent < 3000000 && client->get_iostat().tx_dropped_msgs < 100; sent++) {
    ASSERT_NO_THROW(send_numbered_heartbeat(client.get(), sent));
  }
  const size_t dropped = client->get_iostat().tx_dropped_msgs;

  std::vector<uint8_t> stream;
  std::vector<uint32_t> numbers;
  peer.non_blocking(true);
  wait_until(
    [&]() {
      uint8_t buf[65536];
      asio::error_code ec;
      size_t n;
      while ((n = peer.read_some(asio::buffer(buf), ec)) > 0) {
        stream.insert(stream.end(), buf, buf + n);
      }
      take_heartbeat_numbers(stream, numbers);
      return numbers.size() >= sent - dropped;
    }, std::chrono::seconds(20));

  expect_newest_delivered(numbers, sent, dropped);
  EXPECT_TRUE(client->is_connected()) << "a full queue does not take the link down";

  client->close();
}

static std::string key_to_hex(const std::array<uint8_t, 32> & key, bool upper = false)
{
  const char * digits = upper ? "0123456789ABCDEF" : "0123456789abcdef";
  std::string out;
  out.reserve(key.size() * 2);
  for (const auto byte : key) {
    out.push_back(digits[byte >> 4]);
    out.push_back(digits[byte & 0x0f]);
  }
  return out;
}

static std::string write_temp_key(const std::string & tag, const std::string & content)
{
  std::string tmpl = std::string("/tmp/mavconn-signing-") + tag + "-XXXXXX";
  std::vector<char> path(tmpl.begin(), tmpl.end());
  path.push_back('\0');
  const int fd = ::mkstemp(path.data());
  if (fd < 0) {
    throw std::runtime_error("mkstemp failed");
  }
  const auto written = ::write(fd, content.data(), content.size());
  ::close(fd);
  if (written != static_cast<ssize_t>(content.size())) {
    ::unlink(path.data());
    throw std::runtime_error("write key file failed");
  }
  return std::string(path.data());
}

template<typename M>
static mavlink_message_t raw_message(
  const M & msg, uint8_t sysid = 1, uint8_t compid = 1, bool v1 = false, uint8_t seq = 0)
{
  mavlink_message_t out {};
  mavlink::MsgMap map(out);
  out.sysid = sysid;
  out.compid = compid;
  msg.serialize(map);
  const auto & mi = msg.get_message_info();
  mavlink::mavlink_status_t status {};
  status.current_tx_seq = seq;
  if (v1) {
    status.flags |= MAVLINK_STATUS_FLAG_OUT_MAVLINK1;
  }
  mavlink::mavlink_finalize_message_buffer(
    &out, sysid, compid, &status, mi.min_length, mi.length, mi.crc_extra);
  return out;
}

static std::vector<uint8_t> frame_bytes(const mavlink_message_t & msg)
{
  std::vector<uint8_t> bytes(MAVLINK_MAX_PACKET_LEN);
  bytes.resize(mavlink::mavlink_msg_to_send_buffer(bytes.data(), &msg));
  return bytes;
}

#if __has_include("../src/encoding.hpp")
TEST(ENCODING, hex_decode)
{
  std::array<uint8_t, 4> out {};
  EXPECT_TRUE(hex_decode("00aAfF10", out.data(), out.size()));
  EXPECT_EQ((std::array<uint8_t, 4>{0x00, 0xaa, 0xff, 0x10}), out);

  out = {1, 2, 3, 4};
  EXPECT_FALSE(hex_decode("00aAfF1", out.data(), out.size()));
  EXPECT_FALSE(hex_decode("00aAfF100", out.data(), out.size()));
  EXPECT_FALSE(hex_decode("00aAgF10", out.data(), out.size()));
  EXPECT_EQ((std::array<uint8_t, 4>{1, 2, 3, 4}), out);
  EXPECT_FALSE(hex_decode("00aAfF10", nullptr, out.size()));
  EXPECT_TRUE(hex_decode("", nullptr, 0));
}
#endif

static mavlink::common::msg::HEARTBEAT test_heartbeat()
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
  return hb;
}

TEST(SIGNING, url_options_use_key_file_and_sign_raw_frames)
{
  const std::array<uint8_t, 32> key {
    0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17,
    0x18, 0x19, 0x1a, 0x1b, 0x1c, 0x1d, 0x1e, 0x1f,
    0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27,
    0x28, 0x29, 0x2a, 0x2b, 0x2c, 0x2d, 0x2e, 0x2f};
  const std::string hex = key_to_hex(key, true);
  const std::string key_path = write_temp_key("raw", " \n" + hex + "\t");

  struct Got
  {
    Framing framing {Framing::incomplete};
    msgid_t msgid {0};
    uint8_t magic {0};
    uint8_t flags {0};
  };
  std::mutex mutex;
  std::condition_variable cond;
  std::vector<Got> got;

  auto receiver = MAVConnInterface::open_url_no_connect(
    "udp://127.0.0.1:45110@/?signing_key=" + key_path + "&signing_link_id=1");
  receiver->connect(
    [&](const mavlink_message_t * msg, const Framing framing) {
      std::lock_guard<std::mutex> lock(mutex);
      got.push_back(Got{framing, msg->msgid, msg->magic, msg->incompat_flags});
      cond.notify_all();
    });

  auto sender = MAVConnInterface::open_url_no_connect(
    "udp://127.0.0.1:45111@127.0.0.1:45110/?signing_key=" + key_path +
    "&signing_link_id=2");
  sender->connect(MAVConnInterface::ReceivedCb());

  // Raw v2 and v1 frames are re-finalized and signed for the output link.
  auto hb = test_heartbeat();
  auto raw_v2 = raw_message(hb);
  auto raw_v1 = raw_message(hb, 1, 1, true);
  auto raw_fake_signed = raw_message(hb);
  raw_fake_signed.incompat_flags |= MAVLINK_IFLAG_SIGNED;
  std::memset(raw_fake_signed.signature, 0, sizeof(raw_fake_signed.signature));
  sender->send_message(&raw_v2);
  sender->send_message(&raw_v1);
  sender->send_message(&raw_fake_signed);

  {
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(cond.wait_for(lock, std::chrono::seconds(2), [&]() {return got.size() >= 3;}));
  }
  for (size_t i = 0; i < 3; i++) {
    EXPECT_EQ(got[i].framing, Framing::ok) << "frame " << i;
    EXPECT_EQ(got[i].msgid, mavlink::common::msg::HEARTBEAT::MSG_ID) << "frame " << i;
    EXPECT_EQ(got[i].magic, MAVLINK_STX) << "frame " << i;
    EXPECT_NE(got[i].flags & MAVLINK_IFLAG_SIGNED, 0) << "frame " << i;
  }

  sender->close();
  receiver->close();
  ::unlink(key_path.c_str());
}

TEST(SIGNING, url_options_reject_unsigned_and_bad_signature_even_accept_unsigned)
{
  const std::array<uint8_t, 32> key {
    0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37, 0x38,
    0x39, 0x3a, 0x3b, 0x3c, 0x3d, 0x3e, 0x3f, 0x40,
    0x41, 0x42, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4a, 0x4b, 0x4c, 0x4d, 0x4e, 0x4f, 0x50};
  const std::array<uint8_t, 32> wrong_key {
    0x51, 0x52, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58,
    0x59, 0x5a, 0x5b, 0x5c, 0x5d, 0x5e, 0x5f, 0x60,
    0x61, 0x62, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6a, 0x6b, 0x6c, 0x6d, 0x6e, 0x6f, 0x70};
  const std::string key_path = write_temp_key("strict", key_to_hex(key));
  const std::string wrong_path = write_temp_key("wrong", key_to_hex(wrong_key));
  const auto hb = test_heartbeat();
  const auto hb_frame = frame_bytes(raw_message(hb, 7, 1));

  struct Got
  {
    msgid_t msgid {0};
    Framing framing {Framing::incomplete};
  };
  std::mutex mutex;
  std::condition_variable cond;
  std::vector<Got> got;

  auto strict = MAVConnInterface::open_url_no_connect(
    "udp://127.0.0.1:45112@/?signing_key=" + key_path + "&signing_link_id=1");
  strict->connect(
    [&](const mavlink_message_t * msg, const Framing framing) {
      std::lock_guard<std::mutex> lock(mutex);
      got.push_back(Got{msg->msgid, framing});
      cond.notify_all();
    });

  RawUDP unsigned_sender;
  unsigned_sender.send_to(45112, hb_frame);
  {
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(cond.wait_for(lock, std::chrono::seconds(2), [&]() {return got.size() >= 1;}));
    EXPECT_EQ(got.back().msgid, mavlink::common::msg::HEARTBEAT::MSG_ID);
    EXPECT_EQ(got.back().framing, Framing::bad_signature);
  }

  // An unsigned v1 heartbeat does not pass strict verification either.
  const auto hb_v1_frame = frame_bytes(raw_message(hb, 7, 1, true));
  unsigned_sender.send_to(45112, hb_v1_frame);
  {
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(cond.wait_for(lock, std::chrono::seconds(2), [&]() {return got.size() >= 2;}));
    EXPECT_EQ(got.back().framing, Framing::bad_signature);
  }

  auto wrong = MAVConnInterface::open_url_no_connect(
    "udp://127.0.0.1:45113@127.0.0.1:45112/?signing_key=" + wrong_path +
    "&signing_link_id=2");
  wrong->connect(MAVConnInterface::ReceivedCb());
  send_heartbeat(wrong.get());
  {
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(cond.wait_for(lock, std::chrono::seconds(2), [&]() {return got.size() >= 3;}));
    EXPECT_EQ(got.back().framing, Framing::bad_signature);
  }

  // RADIO_STATUS is still accepted unsigned (SiK radios inject it), but a
  // signed RADIO_STATUS with a wrong signature is not.
  mavlink::common::msg::RADIO_STATUS radio {};
  auto radio_frame = frame_bytes(raw_message(radio, 7, 1));
  unsigned_sender.send_to(45112, radio_frame);
  {
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(cond.wait_for(lock, std::chrono::seconds(2), [&]() {return got.size() >= 4;}));
    EXPECT_EQ(got.back().msgid, mavlink::common::msg::RADIO_STATUS::MSG_ID);
    EXPECT_EQ(got.back().framing, Framing::ok);
  }
  wrong->send_message(radio);
  {
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(cond.wait_for(lock, std::chrono::seconds(2), [&]() {return got.size() >= 5;}));
    EXPECT_EQ(got.back().msgid, mavlink::common::msg::RADIO_STATUS::MSG_ID);
    EXPECT_EQ(got.back().framing, Framing::bad_signature);
  }

  // accept_unsigned=on accepts genuinely unsigned frames, never a bad signature.
  std::mutex accept_mutex;
  std::condition_variable accept_cond;
  std::vector<Got> accepted;
  auto permissive = MAVConnInterface::open_url_no_connect(
    "udp://127.0.0.1:45114@/?signing_key=" + key_path +
    "&signing_link_id=1&accept_unsigned=on");
  permissive->connect(
    [&](const mavlink_message_t * msg, const Framing framing) {
      std::lock_guard<std::mutex> lock(accept_mutex);
      accepted.push_back(Got{msg->msgid, framing});
      accept_cond.notify_all();
    });

  unsigned_sender.send_to(45114, hb_frame);
  {
    std::unique_lock<std::mutex> lock(accept_mutex);
    ASSERT_TRUE(
      accept_cond.wait_for(lock, std::chrono::seconds(2), [&]() {return accepted.size() >= 1;}));
    EXPECT_EQ(accepted.back().msgid, mavlink::common::msg::HEARTBEAT::MSG_ID);
    EXPECT_EQ(accepted.back().framing, Framing::ok);
  }

  auto wrong2 = MAVConnInterface::open_url_no_connect(
    "udp://127.0.0.1:45116@127.0.0.1:45114/?signing_key=" + wrong_path +
    "&signing_link_id=2");
  wrong2->connect(MAVConnInterface::ReceivedCb());
  send_heartbeat(wrong2.get());
  {
    std::unique_lock<std::mutex> lock(accept_mutex);
    ASSERT_TRUE(
      accept_cond.wait_for(lock, std::chrono::seconds(2), [&]() {return accepted.size() >= 2;}));
    EXPECT_EQ(accepted.back().msgid, mavlink::common::msg::HEARTBEAT::MSG_ID);
    EXPECT_EQ(accepted.back().framing, Framing::bad_signature);
  }

  wrong2->close();
  permissive->close();
  wrong->close();
  strict->close();
  ::unlink(key_path.c_str());
  ::unlink(wrong_path.c_str());
}

TEST(SIGNING, url_options_validate_query_and_key_files)
{
  const std::string valid_path = write_temp_key(
    "valid", key_to_hex(std::array<uint8_t, 32> {}));
  auto ok = MAVConnInterface::open_url_no_connect(
    "udp://127.0.0.1:45117@/?signing_key=" + valid_path);
  ok->set_protocol_version(Protocol::V10);
  EXPECT_EQ(Protocol::V20, ok->get_protocol_version());
  ok->close();

  auto boundary = MAVConnInterface::open_url_no_connect(
    "udp://127.0.0.1:45121@/?signing_key=" + valid_path +
    "&signing_link_id=255&accept_unsigned=off");
  boundary->close();

#if __has_include("../src/encoding.hpp")
  SigningOptions no_key_defaults;
  no_key_defaults.link_id = 5;
  no_key_defaults.accept_unsigned = true;
  auto plain = MAVConnInterface::open_url_no_connect(
    "udp://127.0.0.1:45122@/", 1, MAV_COMP_ID_UDP_BRIDGE, nullptr, no_key_defaults);
  EXPECT_FALSE(plain->is_signing_enabled());
  plain->close();

  SigningOptions keyed_defaults;
  keyed_defaults.key_file = valid_path;
  auto keyed = MAVConnInterface::open_url_no_connect(
    "udp://127.0.0.1:45123@/?signing_link_id=7&accept_unsigned=true",
    1, MAV_COMP_ID_UDP_BRIDGE, nullptr, keyed_defaults);
  EXPECT_TRUE(keyed->is_signing_enabled());
  keyed->close();

  auto truthy = MAVConnInterface::open_url_no_connect(
    "udp://127.0.0.1:45124@/?signing_key=" + valid_path + "&accept_unsigned=1");
  EXPECT_TRUE(truthy->is_signing_enabled());
  truthy->close();
  auto falsy = MAVConnInterface::open_url_no_connect(
    "udp://127.0.0.1:45125@/?signing_key=" + valid_path + "&accept_unsigned=false");
  EXPECT_TRUE(falsy->is_signing_enabled());
  falsy->close();
#endif

  EXPECT_THROW(
    {
      (void)MAVConnInterface::open_url_no_connect(
        "udp://127.0.0.1:45118@/?signing_link_id=1");
    },
    DeviceError);
  EXPECT_THROW(
    {
      (void)MAVConnInterface::open_url_no_connect(
        "udp://127.0.0.1:45118@/?accept_unsigned=on");
    },
    DeviceError);

  EXPECT_THROW(
    {
      (void)MAVConnInterface::open_url_no_connect("udp://127.0.0.1:45118@/?signing_key=");
    },
    DeviceError);
  EXPECT_THROW(
    {
      (void)MAVConnInterface::open_url_no_connect(
        "udp://127.0.0.1:45118@/?signing_key=" + valid_path + "&signing_link_id=256");
    },
    DeviceError);
  EXPECT_THROW(
    {
      (void)MAVConnInterface::open_url_no_connect(
        "udp://127.0.0.1:45118@/?signing_key=" + valid_path + "&signing_link_id=-1");
    },
    DeviceError);
  EXPECT_THROW(
    {
      (void)MAVConnInterface::open_url_no_connect(
        "udp://127.0.0.1:45118@/?signing_key=" + valid_path + "&accept_unsigned=maybe");
    },
    DeviceError);
  EXPECT_THROW(
    {
      (void)MAVConnInterface::open_url_no_connect(
        "udp://127.0.0.1:45118@/?signing_key=/tmp/mavconn-no-such-signing-key");
    },
    DeviceError);

  const std::string inline_key = key_to_hex(
    std::array<uint8_t, 32> {
      0x91, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98,
      0x99, 0x9a, 0x9b, 0x9c, 0x9d, 0x9e, 0x9f, 0xa0,
      0xa1, 0xa2, 0xa3, 0xa4, 0xa5, 0xa6, 0xa7, 0xa8,
      0xa9, 0xaa, 0xab, 0xac, 0xad, 0xae, 0xaf, 0xb0});
  try {
    auto inline_link = MAVConnInterface::open_url_no_connect(
      "udp://127.0.0.1:45119@/?signing_key=" + inline_key);
    ADD_FAILURE() << "accepted key data instead of a file path";
    (void)inline_link;
  } catch (const DeviceError & ex) {
    const std::string what = ex.what();
    EXPECT_NE(what.find("file path"), std::string::npos);
    EXPECT_EQ(what.find(inline_key), std::string::npos);
  }

  const std::string bad = "0123456789abcdef0123456789abcdef0123456789abcdef";
  const std::string malformed_paths[] = {
    write_temp_key("short", bad),
    write_temp_key("long", bad + "0123456789abcdef0123456789abcdef"),
    write_temp_key("nonhex", std::string(64, 'g')),
    write_temp_key("empty", ""),
  };
  for (const auto & path : malformed_paths) {
    try {
      auto bad_link = MAVConnInterface::open_url_no_connect(
        "udp://127.0.0.1:45119@/?signing_key=" + path);
      ADD_FAILURE() << "accepted malformed key file " << path;
      (void)bad_link;
    } catch (const DeviceError & ex) {
      const std::string what = ex.what();
      EXPECT_NE(what.find("signing_key"), std::string::npos) << path;
      EXPECT_EQ(what.find("0123456789abcdef"), std::string::npos) << path;
    }
    ::unlink(path.c_str());
  }

  ::unlink(valid_path.c_str());
}

TEST(SIGNING, tcp_l_server_signs_and_verifies_clients)
{
  const std::array<uint8_t, 32> key {
    0x71, 0x72, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78,
    0x79, 0x7a, 0x7b, 0x7c, 0x7d, 0x7e, 0x7f, 0x80,
    0x81, 0x82, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88,
    0x89, 0x8a, 0x8b, 0x8c, 0x8d, 0x8e, 0x8f, 0x90};
  const std::string key_path = write_temp_key("tcp", key_to_hex(key));
  constexpr uint16_t port = 57641;

  std::mutex server_mutex;
  std::condition_variable server_cond;
  int server_ok = 0;
  int server_bad = 0;
  auto server = MAVConnInterface::open_url_no_connect(
    "tcp-l://127.0.0.1:" + std::to_string(port) + "/?signing_key=" + key_path +
    "&signing_link_id=3");
  server->connect(
    [&](const mavlink_message_t *, const Framing framing) {
      std::lock_guard<std::mutex> lock(server_mutex);
      if (framing == Framing::ok) {
        server_ok++;
      } else {
        server_bad++;
      }
      server_cond.notify_all();
    });

  std::mutex client_mutex;
  std::condition_variable client_cond;
  Framing client_framing {Framing::incomplete};
  uint8_t client_flags = 0;
  auto client = MAVConnInterface::open_url_no_connect(
    "tcp://127.0.0.1:" + std::to_string(port) + "/?signing_key=" + key_path +
    "&signing_link_id=4");
  client->connect(
    [&](const mavlink_message_t * msg, const Framing framing) {
      std::lock_guard<std::mutex> lock(client_mutex);
      client_framing = framing;
      client_flags = msg->incompat_flags;
      client_cond.notify_all();
    });
  ASSERT_TRUE(wait_until([&]() {return client->is_connected();}));
  ASSERT_TRUE(wait_until([&]() {return server->get_peers().size() == 1u;}));

  auto hb = test_heartbeat();
  auto raw = raw_message(hb);
  server->send_message(&raw);  // server must pass signing to its accepted client
  {
    std::unique_lock<std::mutex> lock(client_mutex);
    ASSERT_EQ(client_cond.wait_for(lock, std::chrono::seconds(2)), std::cv_status::no_timeout);
  }
  EXPECT_EQ(client_framing, Framing::ok);
  EXPECT_NE(client_flags & MAVLINK_IFLAG_SIGNED, 0);

  send_heartbeat(client.get());
  {
    std::unique_lock<std::mutex> lock(server_mutex);
    ASSERT_TRUE(
      server_cond.wait_for(lock, std::chrono::seconds(2), [&]() {return server_ok >= 1;}));
  }

  auto unsigned_client = MAVConnInterface::open_url_no_connect(
    "tcp://127.0.0.1:" + std::to_string(port) + "/");
  unsigned_client->connect(MAVConnInterface::ReceivedCb());
  ASSERT_TRUE(wait_until([&]() {return unsigned_client->is_connected();}));
  ASSERT_TRUE(wait_until([&]() {return server->get_peers().size() == 2u;}));
  send_heartbeat(unsigned_client.get());
  {
    std::unique_lock<std::mutex> lock(server_mutex);
    ASSERT_TRUE(
      server_cond.wait_for(lock, std::chrono::seconds(2), [&]() {return server_bad >= 1;}));
    EXPECT_EQ(server_ok, 1);
  }

  unsigned_client->close();
  client->close();
  server->close();
  ::unlink(key_path.c_str());
}

TEST(SIGNING, long_running_link_reaches_fresh_receiver)
{
  const std::array<uint8_t, 32> key {0x19, 0x19, 0x19, 0x19, 0x19, 0x19, 0x19, 0x19,
    0x19, 0x19, 0x19, 0x19, 0x19, 0x19, 0x19, 0x19, 0x19, 0x19, 0x19, 0x19, 0x19, 0x19, 0x19, 0x19,
    0x19, 0x19, 0x19, 0x19, 0x19, 0x19, 0x19, 0x19};
  std::mutex mutex;
  std::condition_variable cond;
  auto got = false;
  auto framing = Framing::incomplete;

  auto receiver = std::make_shared<MAVConnUDP>(42, 200, "0.0.0.0", 45130);
  receiver->setup_signing(key, true, 1);
  receiver->connect(
    [&](const mavlink_message_t *, const Framing msg_framing) {
      std::lock_guard<std::mutex> lock(mutex);
      framing = msg_framing;
      got = true;
      cond.notify_all();
    });

  auto sender = std::make_shared<MAVConnUDP>(44, 200, "0.0.0.0", 45131, "localhost", 45130);
  sender->setup_signing(key, true, 2, 1U);
  sender->connect(MAVConnInterface::ReceivedCb());

  send_heartbeat(sender.get());
  {
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(cond.wait_for(lock, std::chrono::seconds(2), [&]() {return got;}));
  }
  EXPECT_EQ(framing, Framing::ok);

  sender->close();
  receiver->close();
}

TEST(SIGNING, forwarded_raw_frames_keep_sequence)
{
  const std::array<uint8_t, 32> key {0x29, 0x29, 0x29, 0x29, 0x29, 0x29, 0x29, 0x29,
    0x29, 0x29, 0x29, 0x29, 0x29, 0x29, 0x29, 0x29, 0x29, 0x29, 0x29, 0x29, 0x29, 0x29, 0x29, 0x29,
    0x29, 0x29, 0x29, 0x29, 0x29, 0x29, 0x29, 0x29};
  const std::string key_path = write_temp_key("sequence", key_to_hex(key));

  std::mutex mutex;
  std::condition_variable cond;
  std::vector<uint8_t> seqs;
  auto receiver = MAVConnInterface::open_url_no_connect(
    "udp://127.0.0.1:45132@/?signing_key=" + key_path + "&signing_link_id=1");
  receiver->connect(
    [&](const mavlink_message_t * msg, const Framing framing) {
      std::lock_guard<std::mutex> lock(mutex);
      if (framing == Framing::ok) {
        seqs.push_back(msg->seq);
      }
      cond.notify_all();
    });
  auto sender = MAVConnInterface::open_url_no_connect(
    "udp://127.0.0.1:45133@127.0.0.1:45132/?signing_key=" + key_path +
    "&signing_link_id=2");
  sender->connect(MAVConnInterface::ReceivedCb());

  const auto hb = test_heartbeat();
  const std::array<uint8_t, 4> want {10, 20, 11, 21};
  for (size_t i = 0; i < want.size(); i++) {
    auto raw = raw_message(hb, (i % 2) ? 2 : 1, 1, false, want[i]);
    sender->send_message(&raw);
  }
  {
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(
      cond.wait_for(lock, std::chrono::seconds(2), [&]() {return seqs.size() >= want.size();}));
  }
  EXPECT_EQ(seqs, std::vector<uint8_t>(want.begin(), want.end()));

  sender->close();
  receiver->close();
  ::unlink(key_path.c_str());
}

TEST(SIGNING, old_signed_frame_rejected_when_rx_timestamp_follows_clock)
{
  const std::array<uint8_t, 32> key {0x39, 0x39, 0x39, 0x39, 0x39, 0x39, 0x39, 0x39,
    0x39, 0x39, 0x39, 0x39, 0x39, 0x39, 0x39, 0x39, 0x39, 0x39, 0x39, 0x39, 0x39, 0x39, 0x39, 0x39,
    0x39, 0x39, 0x39, 0x39, 0x39, 0x39, 0x39, 0x39};
  std::mutex mutex;
  std::condition_variable cond;
  auto got = false;
  auto framing = Framing::incomplete;

  auto receiver = std::make_shared<MAVConnUDP>(42, 200, "0.0.0.0", 45134);
  receiver->setup_signing(key, true, 1, 1U);
  receiver->connect(
    [&](const mavlink_message_t *, const Framing msg_framing) {
      std::lock_guard<std::mutex> lock(mutex);
      framing = msg_framing;
      got = true;
      cond.notify_all();
    });

  auto hb = test_heartbeat();
  mavlink::mavlink_message_t out {};
  mavlink::MsgMap map(out);
  hb.serialize(map);
  const auto & mi = hb.get_message_info();
  mavlink::mavlink_signing_t signing {};
  std::memcpy(signing.secret_key, key.data(), key.size());
  signing.flags = MAVLINK_SIGNING_FLAG_SIGN_OUTGOING;
  signing.link_id = 9;
  signing.timestamp = 2;
  mavlink::mavlink_status_t status {};
  status.signing = &signing;
  mavlink::mavlink_finalize_message_buffer(
    &out, 7, 1, &status, mi.min_length, mi.length, mi.crc_extra);

  RawUDP raw;
  raw.send_to(45134, frame_bytes(out));
  {
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(cond.wait_for(lock, std::chrono::seconds(2), [&]() {return got;}));
  }
  EXPECT_EQ(framing, Framing::bad_signature);

  receiver->close();
}

TEST(SIGNING, received_signed_timestamp_raises_tx_timestamp)
{
  const std::array<uint8_t, 32> key {0x49, 0x49, 0x49, 0x49, 0x49, 0x49, 0x49, 0x49,
    0x49, 0x49, 0x49, 0x49, 0x49, 0x49, 0x49, 0x49, 0x49, 0x49, 0x49, 0x49, 0x49, 0x49, 0x49, 0x49,
    0x49, 0x49, 0x49, 0x49, 0x49, 0x49, 0x49, 0x49};
  const std::string key_path = write_temp_key("floor", key_to_hex(key));
  constexpr uint16_t port = 45135;

  RawUDP peer;
  std::mutex mutex;
  std::condition_variable cond;
  int rx_ok = 0;
  auto link = MAVConnInterface::open_url_no_connect(
    "udp://127.0.0.1:" + std::to_string(port) + "@" + peer.endpoint() +
    "/?signing_key=" + key_path + "&signing_link_id=1");
  link->connect(
    [&](const mavlink_message_t *, const Framing framing) {
      std::lock_guard<std::mutex> lock(mutex);
      if (framing == Framing::ok) {
        rx_ok++;
      }
      cond.notify_all();
    });

  auto receive_frame = [&peer]() {
      std::vector<uint8_t> bytes;
      wait_until([&]() {
        peer.drain(bytes);
        return !bytes.empty();
      });
      return bytes;
    };
  auto signed_timestamp = [](const std::vector<uint8_t> & bytes) {
      uint64_t timestamp = 0;
      const size_t offset = 10 + bytes[1] + 2 + 1;
      std::memcpy(&timestamp, bytes.data() + offset, 6);
      return timestamp;
    };

  send_heartbeat(link.get());
  const auto first = receive_frame();
  ASSERT_GE(first.size(), 25u);
  const auto future_timestamp = signed_timestamp(first) + 100000000ULL;

  auto hb = test_heartbeat();
  mavlink::mavlink_message_t incoming {};
  mavlink::MsgMap map(incoming);
  hb.serialize(map);
  const auto & mi = hb.get_message_info();
  mavlink::mavlink_signing_t signing {};
  std::memcpy(signing.secret_key, key.data(), key.size());
  signing.flags = MAVLINK_SIGNING_FLAG_SIGN_OUTGOING;
  signing.link_id = 7;
  signing.timestamp = future_timestamp;
  mavlink::mavlink_status_t status {};
  status.signing = &signing;
  mavlink::mavlink_finalize_message_buffer(
    &incoming, 9, 1, &status, mi.min_length, mi.length, mi.crc_extra);
  peer.send_to(port, frame_bytes(incoming));
  {
    std::unique_lock<std::mutex> lock(mutex);
    ASSERT_TRUE(cond.wait_for(lock, std::chrono::seconds(2), [&]() {return rx_ok >= 1;}));
  }

  send_heartbeat(link.get());
  const auto second = receive_frame();
  ASSERT_GE(second.size(), 25u);
  EXPECT_GE(signed_timestamp(second), future_timestamp);

  link->close();
  ::unlink(key_path.c_str());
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
